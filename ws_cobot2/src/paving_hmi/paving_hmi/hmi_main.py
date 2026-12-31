"""M0609 보도블럭 자동 시공 HMI (PyQt5 + ROS2). 화면 전용: 로봇 로직 없음.

비전이 없으므로 모든 판단은 로봇이 힘으로 눌러 잰 높이값이다 → 화면도 높이 맵 + 힘 그래프 중심.

화면 구성
  상단  : 작업 상태, 작업 노드/로봇 연결 표시, 비상정지
  단계줄: ① 적재대 확인 → ② 바닥 평탄화 → ③ 블록 설치 → ④ 단차 검사 → 완료
  왼쪽  : 시공 계획, 기준 보정, 운전 버튼 (자동 전용)
  가운데: 단계별 탭 (적재대 높이 맵 / 평탄화 진행 / 설치 맵 / 단차 맵)
  오른쪽: 로봇 상태, 힘 그래프, 알람(선택 버튼은 작업 노드가 보내준 것만 표시)
  아래  : 로그

ROS2: 발행 /paving/cmd, 구독 /paving/status, /dsr01/joint_states  (형식은 protocol.py)
      단차 검사 노드와 직접: 발행 /paving/inspect_request, /paving/inspect_decision, 구독 /paving/inspect_result

변경 (2026-12-13, chan)
  - 힘 그래프: 선(경고·위험)은 그대로, "정지" 문구 → "위험"
  - 칸 번호: 3 2 1 / 6 5 4 / 9 8 7 (protocol.install_order, 실제로 놓는 순서와 같음). ③ 설치·④ 단차 맵 둘 다
  - 로봇 상태 관절: J1~J3 / J4~J6 두 줄 (J6 이 잘리던 문제)
  - 단차 검사 노드 연동: [단차 검사] 버튼, ④ 맵에 검사 결과(칸 번호 + 단차), 검사 노드의 질문(ask)을 알람 패널에 띄우고
    버튼을 누르면 /paving/inspect_decision 으로 답함 (작업 노드 알람이 있으면 그것이 먼저)
  - [재고 측정]: 재고 측정 노드가 없으면 작업 노드에 control stock_measure 를 보냄

V2 (2026-12-14, 브랜치 chan-hmi-v2. V1 = 태그 hmi-v1)
  - 단계별 탭마다 오른쪽 위 [2D | 3D] 전환. 3D 는 view3d.py (pyqtgraph OpenGL, 없으면 2D 만).
    각 그림을 view3d.DualView 로 감싸서 set_data 가 2D·3D 둘 다에 간다. 3D 전용 값은 set_extra (설치: 칸 상태·동작 단계,
    단차: dz·판정·허용값). 그 밖의 화면 동작은 V1 과 같음.
"""
import html
import json
import math
import os
import signal
import sys
import threading
import time
from collections import deque

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
try:
    from rcl_interfaces.msg import Log as RosLog
    HAVE_ROSLOG = True
except ImportError:
    HAVE_ROSLOG = False
from std_msgs.msg import String
from PyQt5.QtCore import QEvent, QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox, QFormLayout, QGridLayout,
    QGroupBox, QHBoxLayout, QInputDialog, QLabel, QLineEdit, QMainWindow, QMessageBox, QProgressBar, QPushButton, QSpinBox, QTabWidget, QTextEdit,
    QSlider, QVBoxLayout, QWidget,
    QScrollArea, QFrame, QSizePolicy,
)

from paving_hmi import protocol as P
from paving_hmi import eta as ETA               # 12-24 chan: 설치 남은 시간 (시뮬 초기값 + RLS 보정 + 몬테카를로 구간)
try:
    from paving_task import eta_sim as ETA_SIM  # 실제 설치 순서 코드를 시간만 세며 돌림
except Exception:                               # noqa: BLE001  작업 노드 패키지가 없으면 ETA 없이
    ETA_SIM = None
from paving_hmi import stt as STT
from paving_hmi import tts as TTS
from paving_hmi import plan_voice as PV
from paving_hmi import gemini as G                     # 12-28 chan
from paving_hmi import dialog as DL                     # 12-28 chan: 대화창 (계획 대화·일반 대화)
from paving_hmi import voice_agent as VA          # 12-28 chan: 음성 명령 이해·상태 질문 대답
from paving_hmi.plan_editor import PlanEditor, set_mic_button
FLAT_FORCE_FIXED = 20.0   # 평탄화 힘 (화면에서 없앰, 작업 노드 plan 형식 호환용)
NOTICE_CLOSE_MS = 5000    # 12-24 chan: 작업 노드 알림(불량 버리기) 팝업이 저절로 닫히는 시간
from paving_hmi.guard import Guard, TAMP_PRESS_FORCE_STOP
from paving_hmi import auth
from paving_hmi.view3d import DualView, Flat3D, Inspect3D, Place3D, Stock3D      # V2: 단계별 탭 2D/3D 전환
from paving_hmi.real3d import RealInspect3D, RealPlace3D, RealStock3D            # 12-15 V3: ①③④ 3D 도 실제 좌표 작업장
from paving_hmi.insp_view import InspectPanel2D, InspectPanel3D                   # 12-28 chan: ④ 위 = 칸·로봇, 아래 = 깊이 높이 지도 (평탄화처럼)
from paving_hmi.depth_view import DepthStore                                      # 12-28 chan: ④ 깊이 결과 파일 읽기
from paving_hmi.sand_view import FlatPanel2D, FlatPanel3D, ProbeRecorder, blade_from_joints                                   # 평탄화 자갈 단면 (12-14)
from paving_hmi import view3d                                                    # V3: 관절값 연동 (JOINT_SOURCE)

# 로그인 권한 (2026-12-14, chan). 역할은 auth.py. 비상정지·정지는 로그인 없이도 항상 된다.
#   작업자(operator): 자동 운전 + 알람 선택 + 힘 영점 + 두산 안전 정지 해제.  관리자(admin): 전부 (시공 계획, 수동 조작, 안전 감시 설정·해제)
OPERATOR_CMDS = ("start", "pause", "resume", "reset", "action")

try:                                        # 두산 오류(E08)·연결 끊김(E09) 토픽
    from dsr_msgs2.msg import RobotDisconnection, RobotError
    HAVE_DSR_MSG = True
except ImportError:
    HAVE_DSR_MSG = False

DSR_ERROR_TOPIC = "/dsr01/error"
DSR_DISCONN_TOPIC = "/dsr01/robot_disconnection"
DSR_LEVEL = {1: "INFO", 2: "WARN", 3: "ERROR"}
DSR_GROUP = {1: "시스템", 2: "모션", 3: "TP", 4: "인버터", 5: "안전 제어기"}

LINK_TIMEOUT = 1.0   # 이 시간 동안 메시지가 없으면 연결 끊김 [s]
FONT = "NanumSquare"

GRAY, ORANGE, GREEN, RED, DARK = "#d5d8dc", "#f5b041", "#58d68d", "#ec7063", "#85929e"
CELL_COLOR = {P.CELL_WAIT: GRAY, P.CELL_DOING: ORANGE, P.CELL_DONE: GREEN, P.CELL_FAIL: RED, P.CELL_SKIP: DARK}
ACCEPT_C, MEASFAIL_C = "#d2b4de", "#f5cba7"
REPAIR_C = "#f39c12"                     # 12-28 chan: 부분 보수 중인 칸
JUDGE_COLOR = {P.J_NONE: GRAY, P.J_PASS: GREEN, P.J_FAIL: RED, P.J_ACCEPT: ACCEPT_C,
               P.J_MEAS_FAIL: MEASFAIL_C, P.J_NOT_INST: DARK}
STATE_COLOR = {
    P.IDLE: "#d5d8dc", P.READY: "#2e86c1", P.CALIB: "#8e44ad", P.RUNNING: "#28b463", P.PAUSED: "#d4ac0d",
    P.ALARM: "#e67e22", P.STOPPED: "#7f8c8d", P.DONE: "#1e8449", P.ESTOP: "#c0392b",
}
STAGE_STYLE = {
    P.S_WAIT: ("#eaecee", "#7f8c8d"), P.S_DOING: ("#28b463", "white"),
    P.S_DONE: ("#a9dfbf", "#145a32"), P.S_ALARM: ("#e67e22", "white"),
}


# ============================================================================
# ROS2 노드
# ============================================================================
class HmiNode(Node):
    def __init__(self):
        super().__init__("paving_hmi")
        self.cmd_pub = self.create_publisher(String, P.CMD_TOPIC, 10)
        self.user = None                  # 로그인한 사용자 (명령 메시지에 "user" 로 실어 보냄 → DB·웹 기록)
        self.mon_pub = self.create_publisher(String, P.MONITOR_TOPIC, 10)     # DB 기록용 로봇 값 (2026-12-14)
        self.log_pub = self.create_publisher(String, P.HMI_LOG_TOPIC, 100)    # DB 기록용 HMI 로그
        self.create_subscription(String, P.STATUS_TOPIC, self.on_status, 10)
        self.create_subscription(JointState, P.JOINT_TOPIC, self.on_joint, 10)
        # 12-30 사용자 "밑으로 내려갔을때 집고 들어올리는게 맞잖아": RG2 손가락 폭 (v2 평탄화 노드 stroke_node.on_hand 와 같은 식)
        self.create_subscription(JointState, P.HAND_TOPIC, self.on_hand, 5)
        self.hand_w, self.hand_time = None, 0.0
        self.status, self.status_time = None, 0.0
        self._bad_t = {}                  # 12-23 chan: 잘못된 메시지 로그 시각 (종류별)
        # 재고 측정 노드 (paving_stock) 와 직접 주고받음
        self.stock_req_pub = self.create_publisher(String, P.STOCK_REQ_TOPIC, 10)
        self.create_subscription(String, P.STOCK_TOPIC, self.on_stock,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.stock_meas, self.stock_time = None, 0.0
        # 단차 검사 노드 (paving_inspect) 와 직접 주고받음
        self.insp_req_pub = self.create_publisher(String, P.INSPECT_REQ_TOPIC, 10)
        self.depth_pub = self.create_publisher(String, P.DEPTH_VIEW_TOPIC,
                                               QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))   # 12-28 chan: ④ 깊이 그림 → 웹
        self.insp_dec_pub = self.create_publisher(String, P.INSPECT_DECISION_TOPIC, 10)
        self.eta_pub = self.create_publisher(String, P.ETA_TOPIC,
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))     # 12-30 chan: 남은 시간 → 웹 (사용자 "hmi 에서 시간 발행하고 UI 는 받아서")
        self.create_subscription(String, P.INSPECT_TOPIC, self.on_inspect,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.insp_meas, self.insp_time = None, 0.0
        # 12-28 chan: 07 부분 보수 상태·요청 (paving_inspect repair_serve)
        self.create_subscription(String, P.REPAIR_TOPIC, self.on_repair,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.repair_req_pub = self.create_publisher(String, P.REPAIR_REQ_TOPIC, 10)
        self.repair_msgs, self.repair_time = deque(maxlen=50), 0.0
        # 12-29 chan: ② 평탄화 v2 답을 직접 받아 2D·3D·AR 에 그림 (flat_v2.py)
        from paving_hmi.flat_v2 import FLAT_RESULT_TOPIC
        self.flat_v2_msgs, self.flat_v2_time = deque(maxlen=200), 0.0
        self.create_subscription(String, FLAT_RESULT_TOPIC, self.on_flat_v2,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.repair_aside = None                      # 12-28 chan: 07 보수가 빼 둔 블록 [{xy, n, angle, where, cells}]
        self.insp_files = deque(maxlen=20)     # 12-28 chan: 깊이 결과 파일 (seq, 인도, 경로) 받은 차례
        # 평탄화 v2 높이 지도 (2026-12-14): surface_probe 가 점마다 보냄. 측정(run)마다 보관, 최근 2개 (쓸기 전·다시 잰 값)
        self.create_subscription(String, P.FLAT_SURF_TOPIC, self.on_flat_surface,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.flat_surf = []
        self.create_subscription(String, P.FLAT_PLAN_TOPIC, self.on_flat_plan,       # 쓸기 계획·진행 (scraper_pick)
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.flat_plan = None
        # 12-15 사용자 "평탄화 집기도 그리퍼 ON/OFF 로": 평탄화 노드 상태를 직접 받아 gripper_closed (scraper_node 에 12-15 추가)
        self.create_subscription(String, "/paving/flat_status", self.on_flat_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.flat_st, self.flat_st_time = {}, 0.0
        # 12-16 chan: 다짐판 노드 상태 (다짐판 쥠·자리·누르기) → 3D 손의 다짐판, 2D 다지기 띠
        self.create_subscription(String, P.TAMP_STATUS_TOPIC, self.on_tamp_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tamp_st, self.tamp_time = {}, 0.0
        # 12-15: 평탄화 노드 로그에서 잰 점 값 ("재기 x …: 닿은 z …") → ProbeRecorder.on_log (노드 값 그대로, 근사 대신)
        self.flat_logs = deque(maxlen=200)
        if HAVE_ROSLOG:
            self.create_subscription(RosLog, "/rosout", self.on_rosout, 100)
        self.joint_deg, self.joint_time = None, 0.0
        self.joint_vel = None                       # 12-31 chan: 관절 속도 [°/s] (DB 기록용으로 robot_monitor 에 실음)
        # 12-28 chan (사용자 "실측에서 AR 위치가 실시간으로 안 바뀜"): 관절값 2초치 (메시지 시각, 관절) → AR 이 영상 찍힌 시각의 자세를 고름
        self.joint_hist = deque(maxlen=250)
        self.ar_stamp = 0.0
        self.guard = Guard(self)          # 사전 차단 감시 (두산 서비스 직접 호출)
        self.dsr_events = []              # ("error", RobotError) / ("disconnect", None)
        self.defects = []                 # 12-24 chan: 블록 불량 기록 (P.DEFECT_TOPIC) → 로그 한 줄씩
        self.ar_views, self.ar_subs = set(), []             # 12-24 chan: AR 화면이 보일 때만 카메라 구독·TCP 읽기
        self.ar_jpeg, self.ar_jpeg_t, self.ar_K = None, 0.0, None
        self.create_subscription(String, P.DEFECT_TOPIC, self.on_defect, 50)
        self.cctv, self.cctv_time = None, 0.0     # 12-28 chan: CCTV 접근 감시 (관제 웹 → /paving/cctv)
        self.create_subscription(String, P.CCTV_TOPIC, self.on_cctv, 10)
        if HAVE_DSR_MSG:
            self.create_subscription(RobotError, DSR_ERROR_TOPIC, lambda m: self.dsr_events.append(("error", m)), 100)
            self.create_subscription(RobotDisconnection, DSR_DISCONN_TOPIC,
                                     lambda m: self.dsr_events.append(("disconnect", None)), 10)

    def send(self, cmd, **kw):
        msg = String()
        if self.user and cmd != "heartbeat":
            kw.setdefault("user", self.user)
        msg.data = json.dumps({"cmd": cmd, **kw}, ensure_ascii=False)
        self.cmd_pub.publish(msg)

    def _parse(self, msg, check, what):
        """12-23 chan (리뷰 18): JSON + 모양 확인. 틀리면 None (받은 시각도 안 바꿔서 이전 값은 '오래된 값'으로 보임)."""
        try:
            d = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            why = "JSON 아님"
        else:
            why = check(d)
            if why is None:
                return d
        now = time.time()
        if now - self._bad_t.get(what, 0.0) > 10.0:          # 같은 종류는 10 s 에 한 번만
            self._bad_t[what] = now
            self.get_logger().error(f"잘못된 {what} 메시지 버림: {why}")
        return None

    def on_status(self, msg):
        d = self._parse(msg, P.check_status, "상태")
        if d is not None:
            self.status, self.status_time = d, time.time()

    def on_stock(self, msg):
        d = self._parse(msg, P.check_stock, "재고 측정")
        if d is not None:
            self.stock_meas, self.stock_time = d, time.time()

    def request_stock(self, need):
        self.stock_req_pub.publish(String(data=json.dumps({"need": need})))

    def on_hand(self, msg):
        if msg.position:
            self.hand_w = float(2 * (math.cos(msg.position[0] + 0.76794) * 55 - 14.4 + 108.505 * math.cos(1.41371)) - 7.3)
            self.hand_time = time.time()

    def hand_empty(self):
        """12-31 chan (bugs_1230 4번): 손가락이 활짝 열려 있으면(빈 그리퍼 약 98 mm, 쥔 블록·도구는 80 mm 아래) True.
        폭을 모르면 None."""
        if self.hand_w is None or time.time() - self.hand_time > 2.0:
            return None
        return self.hand_w > P.HAND_EMPTY_MM

    def scraper_grip(self):
        """손가락 폭이 스크래퍼 손잡이를 쥔 폭인가 (True/False), 폭을 모르면 None."""
        if self.hand_w is None or time.time() - self.hand_time > 2.0:
            return None
        return abs(self.hand_w - P.SCRAPER_HELD_MM) <= 3.0

    def cancel_helpers(self, estop=False):
        """12-23 chan (HMI 버그 A1·A2·B3): HMI 가 직접 맡긴 검사·재고 측정도 [정지]·비상정지·안전 정지로 멈춤.
        (예전엔 작업 노드에만 보내서, 대기·완료 상태에서 HMI [단차 검사]·[재고 측정]으로 시작한 동작은 못 멈췄음)
        estop: 멈춘 자리에서 롤러·스크래퍼를 반납하러 움직이지 않음. 할 일이 없으면 받는 노드가 무시함."""
        d = json.dumps({"cancel": True, "estop": bool(estop)})
        self.insp_req_pub.publish(String(data=d))
        self.stock_req_pub.publish(String(data=d))

    def on_flat_v2(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            if str(d.get("req_id") or "").startswith("patch-"):      # ③ 놓다가 메꾸기: ② 전체 평탄화 결과가 아님
                return
            self.flat_v2_msgs.append(d)
            self.flat_v2_time = time.time()

    def on_repair(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            self.repair_msgs.append(d)
            self.repair_time = time.time()
            if d.get("state") == "starting":          # 12-28 chan: 빼 둔 블록 (3D). 새 보수가 시작되면 비움
                self.repair_aside = None
            if "aside" in d:
                self.repair_aside = d["aside"]

    def on_inspect(self, msg):
        d = self._parse(msg, P.check_inspect, "단차 검사")
        if d is not None:
            self.insp_meas, self.insp_time = d, time.time()
            # 12-28 chan (사용자 "위쪽 아래쪽 양쪽 전부 반영"): 깊이 결과 파일은 받는 순간 모음. 양쪽 검사면 위쪽이 끝나자마자
            #   아래쪽이 시작해 csv 칸이 비므로, 화면 갱신(0.2 s)만 보면 위쪽 파일을 놓칠 수 있음
            path = d.get("csv")
            ready = d.get("state") == "done" or (d.get("ask") or {}).get("code") == "INSPECT_CHECK"      # [확인] 을 기다리는 동안 AR 에 보여야 함
            if ready and path and str(path).endswith(".json"):
                item = (d.get("seq"), d.get("area") or "upper", str(path))
                if not self.insp_files or self.insp_files[-1] != item:
                    self.insp_files.append(item)

    def on_rosout(self, msg):
        if msg.name.endswith("paving_flat") and "닿은 z" in msg.msg:
            self.flat_logs.append(msg.msg)

    def on_flat_surface(self, msg):
        """같은 run 이면 덮어씀. tag=before 가 새로 오면 새 평탄화 → 앞의 것을 지움."""
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error("잘못된 평탄화 높이 메시지")
            return
        runs = [r for r in self.flat_surf if r.get("run") != d.get("run")]
        if d.get("tag") == "before" and all(r.get("run") != d.get("run") for r in self.flat_surf):
            runs = []
            self.flat_plan = None     # 12-15: 새 평탄화면 앞 회의 계획도 지움 (재는 중에 "평탄화 끝" 이 뜨던 것)
        self.flat_surf = (runs + [d])[-2:]

    def on_tamp_status(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(d, dict):
            self.tamp_st, self.tamp_time = d, time.time()     # 12-23 chan (리뷰 9): 받은 시각

    def on_flat_status(self, msg):
        try:
            self.flat_st, self.flat_st_time = json.loads(msg.data), time.time()
        except json.JSONDecodeError:
            pass

    def on_flat_plan(self, msg):
        try:
            self.flat_plan = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error("잘못된 평탄화 계획 메시지")

    def request_inspect(self, tol=None, area=None, no_offset=0, keep_roller=False, cells=None):
        req = {} if tol is None else {"tol": tol}            # cells 생략 = 전체 칸
        if cells:                                            # 12-23 chan (H-3): 고른 칸만 (인도 안 설치번호 1~12)
            req["cells"] = list(cells)
        if area:                                             # 12-18: 없으면 검사 노드가 위쪽 인도로 함
            req.update(area=area, no_offset=no_offset, keep_roller=keep_roller)
        self.insp_req_pub.publish(String(data=json.dumps(req)))

    def send_inspect_decision(self, ask_id, cell, choice):
        self.insp_dec_pub.publish(String(data=json.dumps({"id": ask_id, "cell": cell, "choice": choice})))

    def ar_want(self, view, on):
        """AR 화면이 보이면 카메라 압축 영상·camera_info 구독 + TCP 읽기, 다 숨으면 끔."""
        (self.ar_views.add if on else self.ar_views.discard)(view)
        want = bool(self.ar_views)
        if want != self.guard.want_tcp:              # 12-24 Codex P0: 켜고 끌 때 지난 TCP·영상 버림
            self.guard.want_tcp, self.guard.t_want = want, time.time()
            self.guard.tcp, self.guard.t_tcp = None, 0.0
            self.ar_jpeg, self.ar_jpeg_t = None, 0.0
        if self.ar_views and not self.ar_subs:
            from sensor_msgs.msg import CameraInfo, CompressedImage
            from paving_hmi import ar_view as AR
            from rclpy.qos import qos_profile_sensor_data
            qos = qos_profile_sensor_data      # realsense 는 best effort 로 보냄 → 받는 쪽도 best effort 여야 연결됨
            for t in AR.TOPICS:
                self.ar_subs.append(self.create_subscription(CompressedImage, t, self.on_ar_image, qos))
            for t in AR.INFO_TOPICS:
                self.ar_subs.append(self.create_subscription(CameraInfo, t, self.on_ar_info, qos))
        elif not self.ar_views and self.ar_subs:
            for sub in self.ar_subs:
                self.destroy_subscription(sub)
            self.ar_subs = []

    def on_ar_image(self, msg):
        self.ar_jpeg, self.ar_jpeg_t = msg.data, time.time()
        self.ar_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9     # 12-28 chan: 찍힌 시각

    def on_ar_info(self, msg):
        k = msg.k
        self.ar_K = (k[0], k[4], k[2], k[5])

    def on_cctv(self, msg):
        d = self._parse(msg, P.check_cctv, "CCTV")
        if d is not None:
            self.cctv, self.cctv_time = d, time.time()

    def on_defect(self, msg):
        d = self._parse(msg, P.check_defect, "블록 불량")
        if d is not None:
            self.defects.append(d)
            del self.defects[:-50]

    def on_joint(self, msg):
        if len(msg.position) >= 6:
            self.joint_deg = [math.degrees(p) for p in msg.position[:6]]
            self.joint_time = time.time()
            self.joint_vel = [math.degrees(v) for v in msg.velocity[:6]] if len(msg.velocity) >= 6 else None
            self.guard.on_joint(self.joint_deg, self.joint_time)
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.joint_hist.append((st, self.joint_time, self.joint_deg))

    def joint_at(self, stamp, near=0.15):
        """12-28 chan: 영상 찍힌 시각(stamp)에 가장 가까운 관절값. 시각이 안 맞으면(0 이거나 near 초 넘게 차이) 최신 값.
        → (관절 [deg], 받은 시각) 또는 (None, 0)."""
        h = self.joint_hist
        if not h:
            return None, 0.0
        if stamp > 0:
            best = min(h, key=lambda e: abs(e[0] - stamp))
            if abs(best[0] - stamp) <= near:
                return best[2], best[1]          # 12-29 chan (버그 28): 고른 표본의 받은 시각 (최신 표본 시각이 아님)
        return h[-1][2], h[-1][1]


# ============================================================================
# 그림 위젯
# ============================================================================
class Led(QLabel):
    def __init__(self, text):
        super().__init__(text)
        self.set(False)

    def set(self, on):
        c = "#28b463" if on else "#c0392b"
        self.setStyleSheet(f"color: white; background: {c}; border-radius: 9px; padding: 4px 10px;")


class GridView(QWidget):
    """칸 격자 그림 (적재대 / 설치 / 단차 공용). 아래쪽이 로봇 쪽.
    12-14: 줄 r=0(처음 까는 줄 = jhk 1줄 X 415 mm, 로봇에서 가장 가까움)을 맨 아래에 그림 (그 전엔 맨 위라 실제와 반대였음).
    번호: 아래 줄부터 1 2 3 / 4 5 6 / ... (왼쪽이 1). 칸 인덱스·설치 순서(protocol.install_order)는 그대로."""

    def __init__(self, empty_text):
        super().__init__()
        self.setMinimumSize(420, 300)
        self.empty_text = empty_text
        self.rows = self.cols = 0
        self.shift = False
        self.cells = []        # [(색, 글자)]
        self.current = -1

        self.areas = [""]      # 인도 이름 (양쪽이면 2개, 위쪽 인도 = 로봇 왼쪽, 아래쪽 = 오른쪽)
        self.blocks = []       # 12-23 chan: 칸마다 실제 놓는 자리 {"x","y","dir"} (protocol.plan_blocks). 없으면 예전 격자

    def set_extra(self, blocks=None, **_):
        """12-23 chan (사용자 "기존 사항에서 방향만 바꾸면 되는 일" → 세로 블록은 격자 자리에서 돌리면 겹침
        ("456 왜 저따구로 놓음? 10 11 12도")): 그림 모양(색·번호·로봇 쪽 아래·인도 나란히)은 그대로 두고,
        블록 자리·방향만 작업 노드가 실제로 놓는 좌표로. H = 긴 변이 로봇 앞뒤(화면 세로), V = 긴 변이 로봇 좌우(화면 가로)."""
        self.blocks = list(blocks) if blocks and all(blocks) else []

    def set_data(self, rows, cols, cells, current=-1, shift=False, areas=None):
        """rows x cols 는 인도 한 곳 크기. cells 는 인도 순서대로 rows*cols 씩."""
        self.rows, self.cols, self.cells, self.current, self.shift = rows, cols, cells, current, shift
        self.areas = areas or [""]
        self.update()

    def paintEvent(self, _):
        """12-28 chan: 아래 설명은 예전(세로) 기준. 지금은 90° 돌려 로봇 쪽 왼쪽·인도 가로·양쪽 인도 위아래 (아래 코드 주석).
        12-14 (사용자): 블록은 로봇 기준 세로(긴 쪽이 로봇 앞뒤)로 그림. 로봇에 가까운 줄(r=0)이 아래,
        그 줄의 왼쪽이 1번 (jhk 1번 칸 Y 175 = 로봇 왼쪽). 양쪽 인도는 옆으로 나란히 (위쪽 인도 = 로봇 왼쪽, 아래쪽 = 오른쪽,
        jhk AREA_DY lower -272 mm). 칸 인덱스·설치 순서는 그대로, 그림 위치만."""
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        na = len(self.areas)
        if self.rows * self.cols == 0 or len(self.cells) < self.rows * self.cols * na:
            p.setPen(QColor("#7f8c8d"))
            p.drawText(self.rect(), Qt.AlignCenter, self.empty_text)
            return
        m, gap, band, agap = 14, 6, (18 if any(self.areas) else 0), 28
        if len(self.blocks) == self.rows * self.cols * na:
            self._paint_real(p, m, band, agap, na)
            return
        # 12-28 chan (사용자 "위쪽 아래쪽 도로 세로로 띄우잖아 그냥 가로로, 양쪽 인도도 가로로"): 90° 돌림.
        #   로봇 쪽 = 왼쪽, 오른쪽 = 로봇에서 먼 쪽(+X), 위 = +Y. 양쪽 인도는 위(위쪽 인도)·아래(아래쪽 인도)로 쌓음.
        #   예전: 로봇 쪽 아래, 인도 세로, 양쪽 인도 옆으로 나란히. 칸 인덱스·설치 순서·색·번호는 그대로.
        extra = 0.5 if self.shift else 0.0
        lab = 22                                        # 왼쪽 "◀ 로봇" 글자 폭
        free_w = self.width() - 2 * m - lab - (self.rows - 1) * gap
        free_h = self.height() - 2 * m - na * band - (na - 1) * agap - na * (self.cols - 1) * gap
        w = free_w / self.rows                          # 블록 긴 변 = 로봇 앞뒤 (화면 가로)
        h = free_h / (na * (self.cols + extra))
        if w > 2 * h:                                   # 블록 비율 가로 2 : 세로 1
            w = 2 * h
        else:
            h = w / 2
        area_h = (self.cols + extra) * h + (self.cols - 1) * gap
        tot_w = self.rows * w + (self.rows - 1) * gap
        left = m + lab + (self.width() - 2 * m - lab - tot_w) / 2
        y0 = (self.height() - (na * (area_h + band) + (na - 1) * agap)) / 2
        self._robot_label(p, left, y0, na * (area_h + band) + (na - 1) * agap)
        for a, name in enumerate(self.areas):
            ay = y0 + a * (area_h + band + agap)
            if band:
                p.setPen(QColor("#5d6d7e"))
                p.setFont(QFont(FONT, 9, QFont.Bold))
                p.drawText(QRectF(left, ay, tot_w, band), Qt.AlignLeft | Qt.AlignVCenter, name)
                p.setFont(QFont(FONT, 10))
            for r in range(self.rows):
                x = left + r * (w + gap)                                # r=0 (가까운 줄) 이 맨 왼쪽
                sy = (h + gap) / 2 if (self.shift and r % 2) else 0
                for c in range(self.cols):
                    i = a * self.rows * self.cols + r * self.cols + c
                    y = ay + band + sy + (self.cols - 1 - c) * (h + gap)   # c 큰 쪽(+Y, 먼저 놓는 칸)이 위
                    color, text = self.cells[i]
                    p.setBrush(QColor(color))
                    p.setPen(QPen(QColor("#1b4f72"), 4) if i == self.current else QPen(QColor("#909497"), 1))
                    p.drawRoundedRect(QRectF(x, y, w, h), 5, 5)
                    p.setPen(QColor("#17202a"))
                    p.drawText(QRectF(x, y, w, h), Qt.AlignCenter | Qt.TextWordWrap, text)

    def _robot_label(self, p, left, top, height):
        """12-28 chan: 로봇 쪽이 왼쪽이라는 표시 (세로 글자)."""
        p.save()
        p.setPen(QColor("#5d6d7e"))
        p.setFont(QFont(FONT, 9))
        p.drawText(QRectF(left - 22, top + height / 2 - 40, 16, 16), Qt.AlignCenter, "◀")     # 화살표는 안 돌림
        p.translate(left - 8, top + height / 2 + 8)
        p.rotate(-90)
        p.drawText(QRectF(-40, -14, 80, 14), Qt.AlignCenter, "로봇 쪽")
        p.restore()

    def _paint_real(self, p, m, band, agap, na):
        """12-23 chan: 블록을 실제 놓는 자리(BASE mm)에 그림.
        12-28 chan: 90° 돌림 → 왼쪽 = 로봇 쪽, 오른쪽 = +X (먼 쪽), 위 = +Y. 양쪽 인도는 위아래로 쌓음 (위쪽 인도가 위)."""
        L, W = 75.0, 24.0
        per = self.rows * self.cols
        boxes = []
        for a in range(na):
            bs = self.blocks[a * per:(a + 1) * per]
            xs = [b["x"] + s * (L if b["dir"] == "H" else W) / 2 for b in bs for s in (-1, 1)]
            ys = [b["y"] + s * (W if b["dir"] == "H" else L) / 2 for b in bs for s in (-1, 1)]
            boxes.append((min(xs), max(xs), min(ys), max(ys)))
        span_x = max(bx[1] - bx[0] for bx in boxes)
        span_y = max(bx[3] - bx[2] for bx in boxes)
        lab = 22
        area_w = self.width() - 2 * m - lab
        area_h = (self.height() - 2 * m - na * band - (na - 1) * agap) / na
        s = min(area_w / span_x, area_h / span_y)
        aw, ah = span_x * s, span_y * s
        left = m + lab + (area_w - aw) / 2
        y0 = (self.height() - (na * (ah + band) + (na - 1) * agap)) / 2
        self._robot_label(p, left, y0, na * (ah + band) + (na - 1) * agap)
        for a, name in enumerate(self.areas):
            ay = y0 + a * (ah + band + agap)
            xmin, _, _, ymax = boxes[a]
            if band:
                p.setPen(QColor("#5d6d7e"))
                p.setFont(QFont(FONT, 9, QFont.Bold))
                p.drawText(QRectF(left, ay, aw, band), Qt.AlignLeft | Qt.AlignVCenter, name)
                p.setFont(QFont(FONT, 10))
            for k in range(per):
                i = a * per + k
                b = self.blocks[i]
                lx, ly = (L, W) if b["dir"] == "H" else (W, L)          # lx = X 방향 길이 (화면 가로)
                cx, cy = left + (b["x"] - xmin) * s, ay + band + (ymax - b["y"]) * s
                rc = QRectF(cx - lx * s / 2 + 1, cy - ly * s / 2 + 1, lx * s - 2, ly * s - 2)
                color, text = self.cells[i]
                p.setBrush(QColor(color))
                # 12-28 chan: 3장 한 번에 놓으면 작업 중(주황) 칸 모두 굵은 테두리
                p.setPen(QPen(QColor("#1b4f72"), 4) if i == self.current or color == ORANGE else QPen(QColor("#909497"), 1))
                p.drawRoundedRect(rc, 4, 4)
                p.setPen(QColor("#17202a"))
                p.setFont(QFont(FONT, max(6, min(10, int(min(rc.width(), rc.height()) / 4)))))
                p.drawText(rc, Qt.AlignCenter | Qt.TextWordWrap, text if min(rc.width(), rc.height()) > 40 else text.split("\n")[0])


class StockView(QWidget):
    """적재 기둥 그림: 기둥마다 쌓인 블록 수 (눌러서 잰 높이 / 블록 두께)."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 300)
        self.slots = []          # [(개수 또는 None, 높이 또는 None, 측정 실패)]
        self.current, self.max_stack, self.next = -1, 3, None
        self.piles = None        # 12-28 chan: 3장씩 쌓는 적재대 (작업 노드 stock.piles). 있으면 적재대 하나를 층으로 그림

    def set_extra(self, piles=None, **_):
        self.piles = piles or None
        self.update()

    def paint_piles(self, p):
        """12-28 chan (사용자 "적재대 하나로 3개 쌓아서 층으로 표시"): 앞에서 본 적재대 하나. 한 층 = 3장 나란히,
        줄마다 쌓인 만큼. 맨 위 불량은 빨강. 오른쪽에 꺼내 둔 블록 (판·도로)."""
        layers, lines, stack, rack, road, bad, total = P.piles_summary(self.piles)
        m = P.main_pile(self.piles)
        tops = P.pile_tops(m) if m else {}                 # 맨 위 블록 줄 → 불량
        side_w, left = 150, 56
        W, H = self.width() - side_w - left - 20, self.height() - 80
        cap = max(layers, self.max_stack, 3)
        bw = min(W / 3 - 6, 140)
        bh = min((H - 20) / cap, bw * 0.5)
        x0 = left + (W - 3 * (bw + 6)) / 2
        bottom = 40 + H
        p.setPen(QColor("#17202a"))
        p.setFont(QFont(FONT, 12, QFont.Bold))
        p.drawText(QRectF(left, 8, W, 26), Qt.AlignCenter,
                   f"적재대  {layers}층 · {stack}장" + (" · 재는 중" if self.current >= 0 else ""))
        p.setBrush(QColor("#aab7b8"))
        p.setPen(Qt.NoPen)
        p.drawRect(QRectF(x0 - 10, bottom, 3 * (bw + 6) + 14, 8))
        for i, n in enumerate(lines[:3] if lines else []):
            x = x0 + i * (bw + 6)
            for k in range(n):
                top = k == n - 1
                col = RED if top and tops.get(i) is True else (GREEN if k % 2 == 0 else "#82e0aa")
                p.setBrush(QColor(col))
                p.setPen(QPen(QColor("#1e8449"), 1))
                p.drawRoundedRect(QRectF(x, bottom - (k + 1) * bh + 2, bw, bh - 4), 4, 4)
            p.setPen(QColor("#17202a"))
            p.setFont(QFont(FONT, 10))
            p.drawText(QRectF(x, bottom + 10, bw, 20), Qt.AlignCenter, f"{i + 1}줄 {n}장" + (" · 불량" if tops.get(i) is True else ""))
        for k in range(cap):                               # 왼쪽 층 번호
            p.setPen(QColor("#7f8c8d"))
            p.setFont(QFont(FONT, 9))
            p.drawText(QRectF(x0 - 48, bottom - (k + 1) * bh, 34, bh), Qt.AlignRight | Qt.AlignVCenter, f"{k + 1}층")
        sx = self.width() - side_w - 10                    # 꺼내 둔 블록
        p.setPen(QColor("#17202a"))
        p.setFont(QFont(FONT, 10, QFont.Bold))
        p.drawText(QRectF(sx, 40, side_w, 20), Qt.AlignLeft, "꺼내 둔 블록")
        p.setFont(QFont(FONT, 10))
        y = 66
        for name, n in (("판", rack), ("도로", road)):
            p.setPen(QColor("#17202a"))
            p.drawText(QRectF(sx, y, side_w, 18), Qt.AlignLeft, f"{name} {n}장")
            for k in range(min(n, 9)):
                p.setBrush(QColor("#f5b041"))
                p.setPen(QPen(QColor("#b9770e"), 1))
                p.drawRoundedRect(QRectF(sx + (k % 3) * 30, y + 22 + (k // 3) * 16, 26, 12), 3, 3)
            y += 22 + 16 * max(1, (min(n, 9) + 2) // 3) + 14
        p.setPen(QColor("#c0392b") if bad else QColor("#17202a"))
        p.setFont(QFont(FONT, 10, QFont.Bold))
        p.drawText(QRectF(sx, y, side_w, 40), Qt.AlignLeft | Qt.TextWordWrap,
                   f"모두 {total}장" + (f"\n맨 위 불량 {bad}장" if bad else ""))

    def set_data(self, slots, current, max_stack, nxt=None):
        self.slots, self.current, self.max_stack, self.next = slots, current, max(max_stack, 1), nxt
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        if self.piles:                                     # 12-28 chan: 3장씩 쌓는 적재대
            self.paint_piles(p)
            return
        n = len(self.slots)
        if not n:
            return
        m, gap = 20, 24
        W = (self.width() - 2 * m - (n - 1) * gap) / n
        top, bottom = m + 22, self.height() - m - 40
        cap = max(self.max_stack, max((c or 0 for c, _, _ in self.slots), default=0))
        bh = min((bottom - top) / cap, W * 0.45)
        for i, (cnt, h, failed) in enumerate(self.slots):
            x = m + i * (W + gap)
            p.setPen(QColor("#17202a"))
            p.setFont(QFont(FONT, 10, QFont.Bold))
            p.drawText(QRectF(x, m, W, 20), Qt.AlignCenter, f"기둥 {i + 1}" + ("  ◀ 다음" if i == self.next else ""))
            # 바닥판
            p.setBrush(QColor("#aab7b8"))
            p.setPen(Qt.NoPen)
            p.drawRect(QRectF(x - 4, bottom, W + 8, 6))
            if i == self.current:      # 측정 중
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#1b4f72"), 3))
                p.drawRoundedRect(QRectF(x - 8, top - 4, W + 16, bottom - top + 14), 6, 6)
            for k in range(cnt or 0):
                p.setBrush(QColor(GREEN))
                p.setPen(QPen(QColor("#1e8449"), 1))
                p.drawRoundedRect(QRectF(x, bottom - (k + 1) * bh + 2, W, bh - 4), 4, 4)
            p.setFont(QFont(FONT, 10))
            if failed:
                text, color = "측정 실패", "#c0392b"
            elif cnt is None:
                text, color = "측정 전", "#7f8c8d"
            else:
                text, color = f"{cnt}개 · {h:.1f} mm" if h is not None else f"{cnt}개", "#17202a"
            p.setPen(QColor(color))
            p.drawText(QRectF(x - 10, bottom + 10, W + 20, 22), Qt.AlignCenter, text)


class FlatView(QWidget):
    """평탄화 영역을 위에서 본 그림: 판이 쓸고 지나간 정도.
    2026-12-13: 긁기 1회 = 한 방향. 홀수 회차는 왼쪽 → 오른쪽, 짝수 회차는 오른쪽 → 왼쪽 (좌우좌우)."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(420, 300)
        self.passes, self.done, self.prog, self.tool, self.ratio = 0, 0, 0.0, "보관", 0.75
        self.pf = None            # 정밀 모드 상태 (flat 딕셔너리) — None 이면 고속 모드 그림 (12-15)

    def set_data(self, passes, done, prog, tool, ratio):
        self.passes, self.done, self.prog, self.tool, self.ratio = passes, done, prog, tool, ratio
        self.update()

    def set_precise(self, f):
        """정밀 모드면 상태의 flat 딕셔너리, 고속이면 None (12-15)."""
        self.pf = f
        self.update()

    def paint_precise(self, p):
        """정밀 모드 (12-15): 인도 위에서 본 그림 + 단계 4칸(재기 → 계획 → 쓸기 → 다시 재기) + 편차(σ) 전·예상·후.
        재기: 인도 가운데 줄에 점 steps 개, 잰 점은 진하게. 쓸기: 계획 쓸기 수만큼 칸 (끝난 것 초록, 지금 것 주황)."""
        f = self.pf
        ph = f.get("phase")
        m = 20
        W = self.width() - 2 * m
        H = min(self.height() - 2 * m - 110, W * self.ratio)
        area = QRectF(m, m, W, H)
        p.setBrush(QColor("#e5d3b3"))
        p.setPen(QPen(QColor("#7d6608"), 2, Qt.DashLine))
        p.drawRect(area)
        steps, step = f.get("steps") or 0, f.get("step") or 0
        if ph in ("measure", "remeasure") and steps:       # 재는 점 (가운데 줄)
            for i in range(steps):
                x = m + W * (i + 0.5) / steps
                done = i < step
                p.setPen(Qt.NoPen)
                p.setBrush(QColor("#1e8449" if ph == "remeasure" and done else "#6e2c00" if done else "#d5c4a1"))
                p.drawEllipse(QPointF(x, m + H / 2), 5 if done else 3.5, 5 if done else 3.5)
        n, k = f.get("passes") or 0, f.get("pass_done") or 0
        if ph == "sweep" and n:                            # 쓸기 진행 (지금 쓸기는 진행 비율만큼 덮음)
            p.setBrush(QColor(195, 155, 211, 160))
            p.setPen(Qt.NoPen)
            p.drawRect(QRectF(m, m, W * min(1.0, (k + (f.get("progress") or 0.0)) / n), H))
        title = {"measure": f"높이 재기 {step}/{steps}점", "plan": "쓸기 계획 계산 중",
                 "sweep": f"쓸기 {min(k + 1, n)}/{n}" if n else "쓸기",
                 "remeasure": f"다시 재기 {step}/{steps}점"}.get(ph, "정밀 평탄화" + (f" · {self.tool}" if self.tool else ""))
        p.setPen(QColor("#17202a"))
        p.setFont(QFont(FONT, 13, QFont.Bold))
        p.drawText(QRectF(m, m + 8, W, 24), Qt.AlignCenter, "정밀 모드 · " + title)
        # 단계 4칸
        y = m + H + 12
        names = [k_ for k_, _ in P.FLAT_PHASES]
        cur = names.index(ph) if ph in names else -1
        if cur < 0 and f.get("after_sd") is not None:
            cur = len(names)                               # 다 끝남
        bw = (W - 3 * 8) / 4
        p.setFont(QFont(FONT, 10, QFont.Bold))
        for i, (_, ko) in enumerate(P.FLAT_PHASES):
            c = GREEN if i < cur else ORANGE if i == cur else GRAY
            r = QRectF(m + i * (bw + 8), y, bw, 24)
            p.setBrush(QColor(c))
            p.setPen(QPen(QColor("#909497"), 1))
            p.drawRoundedRect(r, 4, 4)
            p.setPen(QColor("#17202a"))
            p.drawText(r, Qt.AlignCenter, f"{i + 1}. {ko}")
        # 편차 (σ, mm): 전 → 예상 → 후
        def v(key):
            x = f.get(key)
            return "-" if x is None else f"{float(x):.2f}"
        p.setFont(QFont(FONT, 11))
        p.drawText(QRectF(m, y + 32, W, 22), Qt.AlignLeft,
                   f"높이 편차 σ  전 {v('before_sd')}  →  계획 예상 {v('predict_sd')}  →  후 {v('after_sd')} mm")
        p.drawText(QRectF(m, y + 56, W, 20), Qt.AlignLeft, f"평탄화 판: {self.tool}")

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        if self.pf is not None:                  # 정밀 모드 (12-15)
            self.paint_precise(p)
            return
        top_h = self.height()
        if self.passes == 0:
            p.setPen(QColor("#7f8c8d"))
            p.drawText(QRectF(0, 0, self.width(), top_h), Qt.AlignCenter, "시공 계획을 적용하세요")
            return
        m = 20
        W = self.width() - 2 * m
        H = max(30, min(top_h - 2 * m - 60, W * self.ratio))
        area = QRectF(m, m, W, H)
        # 바닥: 평탄화 횟수만큼 진해짐
        level = self.done / self.passes
        base = QColor("#d7bde2").darker(100 + int(25 * level)) if level < 1 else QColor("#c39bd3")
        p.setBrush(QColor("#e5d3b3") if self.done == 0 else base)
        p.setPen(QPen(QColor("#7d6608"), 2, Qt.DashLine))
        p.drawRect(area)
        to_left = self.done % 2 == 1    # 지금 긁는 회차(done+1)가 짝수면 오른쪽 → 왼쪽
        if self.prog > 0 and self.done < self.passes:   # 이번 회차에 쓸고 지나간 부분
            p.setBrush(QColor(195, 155, 211, 160))
            p.setPen(Qt.NoPen)
            sw = W * self.prog
            p.drawRect(QRectF(m + W - sw, m, sw, H) if to_left else QRectF(m, m, sw, H))
            px = m + W - sw if to_left else m + sw
            p.setBrush(QColor("#2c3e50"))
            p.drawRoundedRect(QRectF(px - 7, m - 8, 14, H + 16), 4, 4)   # 평탄화 판
            p.setPen(QColor("#2c3e50"))
            p.setFont(QFont(FONT, 16, QFont.Bold))
            p.drawText(QRectF(px - 30 + (-22 if to_left else 22), m + H / 2 + 14, 60, 24), Qt.AlignCenter,
                       "◀" if to_left else "▶")   # 판이 가는 방향
        p.setPen(QColor("#17202a"))
        p.setFont(QFont(FONT, 13, QFont.Bold))
        p.drawText(area, Qt.AlignCenter, f"평탄화 {self.done} / {self.passes} 회")
        # 회차 표시
        p.setFont(QFont(FONT, 10))
        bw = min(60, (W - (self.passes - 1) * 6) / self.passes)
        for i in range(self.passes):
            c = GREEN if i < self.done else (ORANGE if i == self.done and self.prog > 0 else GRAY)
            p.setBrush(QColor(c))
            p.setPen(QPen(QColor("#909497"), 1))
            r = QRectF(m + i * (bw + 6), m + H + 14, bw, 20)
            p.drawRoundedRect(r, 4, 4)
            p.setPen(QColor("#17202a"))
            p.drawText(r, Qt.AlignCenter, "▶" if i % 2 == 0 else "◀")   # 회차별 방향 (좌우좌우)
        p.setPen(QColor("#17202a"))
        p.drawText(QRectF(m, m + H + 38, W, 20), Qt.AlignLeft, f"평탄화 판: {self.tool}")


class ForceGraph(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(70)                 # 12-30 chan: 120 → 70, 남는 높이는 늘어남 (오른쪽 칸 한 화면에)
        self.data = deque(maxlen=200)
        self.limit = P.FORCE_DANGER_N      # 위험선 (2026-12-14: 9 N 고정)
        self.warn = P.FORCE_WARN_N         # 경고선 (8 N 고정)

    def add(self, v, limit, warn=None):
        """v = None 이면 값 없음(지연·미수신) → 선을 끊고 회색 띠로 (12-23 chan, 리뷰 20: 0 N 으로 그리면 무부하처럼 보였음)."""
        self.data.append(v)
        self.limit = limit or self.limit
        self.warn = warn or self.limit * P.FORCE_WARN_RATIO
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#fdfefe"))
        W, H = self.width(), self.height()
        top = max(self.limit * 1.25, max((v for v in self.data if v is not None), default=0) * 1.05, 1.0)
        wy = H - H * self.warn / top
        p.fillRect(QRectF(0, 0, W, wy), QColor(241, 196, 15, 28))      # 경고선 위 구간 옅게 표시
        p.setPen(QPen(QColor("#d4ac0d"), 1, Qt.DashLine))
        p.drawLine(0, int(wy), W, int(wy))
        p.drawText(W - 70, int(wy) - 3, f"경고 {self.warn:.0f}N")
        ly = H - H * self.limit / top
        p.setPen(QPen(QColor("#e74c3c"), 1, Qt.DashLine))
        p.drawLine(0, int(ly), W, int(ly))
        p.drawText(4, int(ly) - 3, f"위험 {self.limit:.0f}N")
        if len(self.data) < 2:
            return
        step = W / (self.data.maxlen - 1)
        pts = [(i * step, None if v is None else H - H * max(0.0, v) / top, v) for i, v in enumerate(self.data)]
        for x, y, v in pts:
            if v is None:
                p.fillRect(QRectF(x, 0, max(step, 1.0), H), QColor(127, 140, 141, 40))
        for (x1, y1, v1), (x2, y2, v) in zip(pts, pts[1:]):
            if v1 is None or v is None:
                continue
            c = "#c0392b" if v >= self.limit else "#e67e22" if v >= self.warn else "#2874a6"
            p.setPen(QPen(QColor(c), 2))
            p.drawLine(int(x1), int(y1), int(x2), int(y2))


# ============================================================================
# 메인 창
# ============================================================================
def alarm_title(a):
    """[E05 INSERT_FAIL] 18번 칸 · 31.2 N > 한계 30 N"""
    e = P.ALARM_E.get(a["code"])
    t = f"[{e + ' ' if e else ''}{a['code']}]"
    if a.get("cell"):
        t += f" {a['cell']}번 칸"
    if a.get("value") is not None and a.get("limit") is not None:
        u, v, lim = a.get("unit", ""), a["value"], a["limit"]
        if u == "개":
            t += f" · 보유 {v:g}개 / 필요 {lim:g}개"
        elif u == "mm":
            t += f" · {v:+g} mm (허용 ±{lim:g} mm)"
        else:
            t += f" · {v:g} {u} (한계 {lim:g} {u})"
    return t


class LoginDialog(QDialog):
    """아이디·비밀번호 로그인 (2026-12-14). 맞으면 self.user, self.role 이 채워진다."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("로그인")
        self.user = self.role = None
        f = QFormLayout(self)
        self.ed_id, self.ed_pw = QLineEdit(), QLineEdit()
        self.ed_pw.setEchoMode(QLineEdit.Password)
        self.lbl_err = QLabel("")
        self.lbl_err.setStyleSheet("color: #c0392b;")
        f.addRow(QLabel("<b>보도블럭 자동 시공 HMI</b>"))
        f.addRow("아이디", self.ed_id)
        f.addRow("비밀번호", self.ed_pw)
        f.addRow(self.lbl_err)
        bb = QDialogButtonBox()
        bb.addButton("로그인", QDialogButtonBox.AcceptRole)
        bb.addButton("취소", QDialogButtonBox.RejectRole)
        bb.accepted.connect(self.try_login)
        bb.rejected.connect(self.reject)
        f.addRow(bb)
        self.setMinimumWidth(320)

    def try_login(self):
        role = auth.check(self.ed_id.text(), self.ed_pw.text())
        if role is None:
            self.lbl_err.setText("아이디 또는 비밀번호가 틀립니다")
            self.ed_pw.clear()
            return
        self.user, self.role = self.ed_id.text().strip(), role
        self.accept()


class JointDialog(QDialog):
    """관절 각도 조작 창 (2026-12-14). J1~J6 세로 슬라이더를 위아래로 끌어 목표 각도를 정하고,
    손을 떼면 그 자세로 이동 요청 (/paving/cmd control move_joint → 작업 노드가 movej).
    관리자 로그인 + 대기·정지·완료 상태에서만 슬라이더가 움직인다. 움직이는 중이 아니면 슬라이더는 현재 각도를 따라간다."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.setWindowTitle("관절·직교 조작")
        self.t_sent = 0.0
        v = QVBoxLayout(self)
        v.addWidget(QLabel("슬라이더를 위아래로 끌고 <b>손을 떼면</b> 그 각도로 이동합니다 (한 관절씩, "
                           f"{P.JOG_VEL:.0f} °/s x 속도 %)."))
        row = QHBoxLayout()
        self.sl, self.lbl_tgt, self.lbl_cur = [], [], []
        for i, lim in enumerate(P.JOG_LIMIT_DEG):
            col = QVBoxLayout()
            name = QLabel(f"<b>J{i + 1}</b>"); name.setAlignment(Qt.AlignCenter)
            tgt, cur = QLabel("-"), QLabel("-")
            for l in (tgt, cur):
                l.setAlignment(Qt.AlignCenter); l.setFont(QFont("Monospace", 9))
            s = QSlider(Qt.Vertical)
            s.setRange(int(-lim), int(lim)); s.setMinimumHeight(260); s.setPageStep(5)
            s.setToolTip(f"J{i + 1}: {-lim:.0f} ~ {lim:.0f}°")
            s.valueChanged.connect(lambda x, l=tgt: l.setText(f"목표 {x:+d}"))
            s.sliderReleased.connect(lambda i=i: self.send(i))
            col.addWidget(name); col.addWidget(tgt); col.addWidget(s, 1, Qt.AlignHCenter); col.addWidget(cur)
            row.addLayout(col)
            self.sl.append(s); self.lbl_tgt.append(tgt); self.lbl_cur.append(cur)
        v.addLayout(row)
        # 12-29 chan (사용자 "평탄화 빼고 전부 반영", H-11): 직교 X·Y·Z 이동. 누를 때마다 정한 mm 만큼 movel (자세 그대로)
        #   작업 노드가 목표를 protocol.JOG_LINE_BOX 안으로 자름
        box = QGroupBox("직교 이동 (BASE 좌표, 자세 그대로)")
        gl = QGridLayout(box)
        self.cb_step = QComboBox()
        for mm in (1, 5, 10, 50):
            self.cb_step.addItem(f"{mm} mm", float(mm))
        self.cb_step.setCurrentIndex(2)
        gl.addWidget(QLabel("한 번에"), 0, 0); gl.addWidget(self.cb_step, 0, 1)
        self.lbl_tcp = QLabel("TCP -"); self.lbl_tcp.setFont(QFont("Monospace", 9))
        gl.addWidget(self.lbl_tcp, 0, 2, 1, 4)
        self.line_btns = []
        for r, k in enumerate("XYZ", start=1):
            gl.addWidget(QLabel(f"<b>{k}</b>"), r, 0)
            for c, sgn in enumerate((-1, 1)):
                b = QPushButton(f"{k} {'−' if sgn < 0 else '+'}")
                b.clicked.connect(lambda _=False, i=r - 1, sg=sgn: self.send_line(i, sg))
                gl.addWidget(b, r, 1 + c)
                self.line_btns.append(b)
        v.addWidget(box)
        self.lbl_msg = QLabel("")
        v.addWidget(self.lbl_msg)
        bb = QDialogButtonBox(); bb.addButton("닫기", QDialogButtonBox.RejectRole); bb.rejected.connect(self.reject)
        v.addWidget(bb)
        self.timer = QTimer(self); self.timer.timeout.connect(self.refresh); self.timer.start(200)
        self.refresh(force=True)

    def can_move(self):
        s = self.win.node.status
        if not P.CAPS["move_joint"]:                       # 12-23 chan (리뷰 7): 작업 노드에 아직 없음 → 임시로 끔
            return False, "관절 조작은 아직 작업 노드에 구현되지 않아 꺼 두었습니다"
        if self.win.role != "admin":
            return False, "관리자만 조작할 수 있습니다"
        ok, why = self.win.interlock("manual")             # 12-23 chan (리뷰 1): 검사·재고·예약 시작과 겹치지 않게
        if not ok:
            return False, why
        if not s or s.get("state") not in P.MANUAL_STATES:
            return False, "대기·정지·완료 상태에서만 움직일 수 있습니다"
        if self.win.node.joint_deg is None or time.time() - self.win.node.joint_time > LINK_TIMEOUT:
            return False, "관절 값(joint_states)이 안 들어옵니다"
        if self.win.node.guard.is_fault():
            return False, "로봇이 안전 정지 상태입니다. 먼저 [안전 정지 해제]"
        return True, ""

    def refresh(self, force=False):
        ok, why = self.can_move()
        for s in self.sl:
            s.setEnabled(ok)
        lok, lwhy = self.can_line(ok, why)
        for b in getattr(self, "line_btns", []):
            b.setEnabled(lok)
        tcp = self.win.node.guard.tcp
        if hasattr(self, "lbl_tcp"):
            self.lbl_tcp.setText("TCP " + (" ".join(f"{k}{x:+.1f}" for k, x in zip("XYZ", tcp[:3])) if tcp else "-")
                                 + (f"  ({lwhy})" if ok and not lok else ""))
        jd = self.win.node.joint_deg
        jv = self.win.node.guard.jvel
        moving = bool(jv) and max(abs(x) for x in jv) > 0.5
        if jd is not None:
            for i, s in enumerate(self.sl):
                self.lbl_cur[i].setText(f"현재 {jd[i]:+.1f}")
                # 끄는 중·이동 중·보낸 직후가 아니면 슬라이더를 현재 각도에 맞춤
                if force or not (s.isSliderDown() or moving or time.time() - self.t_sent < 1.5):
                    s.blockSignals(True); s.setValue(int(round(jd[i]))); s.blockSignals(False)
                    self.lbl_tgt[i].setText(f"목표 {s.value():+d}")
        self.lbl_msg.setText(why or ("이동 중..." if moving else "준비"))
        self.lbl_msg.setStyleSheet("color: #c0392b;" if why else "")

    def can_line(self, ok=None, why=""):
        """12-29 chan: 직교 이동 = 관절 조작 조건 + 작업 노드 지원 + TCP 값이 새로움."""
        if ok is None:
            ok, why = self.can_move()
        if not ok:
            return False, why
        if not P.CAPS.get("move_line"):
            return False, "직교 이동은 작업 노드에 없어 꺼 두었습니다"
        g = self.win.node.guard
        if g.tcp is None or time.time() - (g.t_tcp or 0) > 2.0:
            return False, "TCP 값이 안 들어옵니다 (직교 이동 안 됨)"
        return True, ""

    def send_line(self, i, sgn):
        ok, why = self.can_line()
        if not ok:
            self.win.log("WARN", f"직교 이동 안 됨: {why}")
            return
        d = [0.0, 0.0, 0.0]
        d[i] = sgn * float(self.cb_step.currentData())
        cur = self.win.node.guard.tcp
        x, y, z, cut = P.clip_line_target(cur, d)
        if all(abs(a - b) < 0.05 for a, b in zip((x, y, z), cur[:3])):
            self.win.log("WARN", f"직교 이동: {'XYZ'[i]} 가 작업 범위 끝이라 더 못 갑니다")
            return
        self.t_sent = time.time()
        self.win.cmd("control", "INFO", f"수동: 직교 {'XYZ'[i]} {d[i]:+.0f} mm → X {x:.0f} Y {y:.0f} Z {z:.0f}"
                     + (" (범위 끝으로 자름)" if cut else ""), command="move_line", delta=d)

    def send(self, i):
        ok, why = self.can_move()
        jd = self.win.node.joint_deg
        if not ok or jd is None:
            self.win.log("WARN", f"관절 조작 안 됨: {why}")
            self.refresh(force=True)
            return
        pos = [round(x, 2) for x in jd]
        lim = P.JOG_LIMIT_DEG[i]
        pos[i] = float(max(-lim, min(lim, self.sl[i].value())))
        if abs(pos[i] - jd[i]) < 0.5:
            return
        self.t_sent = time.time()
        self.win.cmd("control", "INFO", f"수동: 관절 J{i + 1} {jd[i]:+.1f} → {pos[i]:+.1f}°", command="move_joint", pos=pos)


class MainWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        # V3 (브랜치 chan-hmi-v3): 3D 장면의 M0609 가 로봇 관절값(/dsr01/joint_states)을 따라 실시간으로 움직임.
        # 값이 1초(LINK_TIMEOUT) 넘게 끊기면 홈 자세. V2 는 이 줄이 없어서 홈 자세 고정
        view3d.JOINT_SOURCE = lambda: (node.joint_deg if node.joint_deg and time.time() - node.joint_time < LINK_TIMEOUT
                                       else None)
        # 12-15 사용자 "그리퍼 열고 닫고 하게": 3D 그리퍼 손가락 = 작업 노드 상태의 gripper_closed (없으면 벌림)
        # 12-15: 모든 3D 탭 팔에 스크래퍼. 실측 "집고 놓는 모션 안 나옴" → 집는 중·반납 중에는 그리퍼가 닫혀 있을 때만 손에 (아니면 받침에)
        def _scraper_held():
            st = getattr(node, "status", None) or {}
            tool = str((st.get("flat") or {}).get("tool"))
            # 12-15 사용자 "왜 못집음?": 평탄화만 따로 돌리면 작업 노드 상태에 tool 이 없어 받침에 남아 보였음
            #   → 평탄화 노드가 직접 보내는 tool (/paving/flat_status) 을 먼저 봄
            if node.flat_st.get("tool"):
                tool = str(node.flat_st["tool"])
            # 12-15 사용자 "아직도 집은 상태": 집는 중에 작업 노드 gripper_closed(① 적재대 잴 때 오므린 값)를 봐서 미리 쥐었음.
            # 12-15 사용자 "그리퍼 ON/OFF 로": 평탄화 노드 gripper_closed (/paving/flat_status) 가 있으면 그것으로 — 집는 중·반납 중에 다물면 손에
            fs = node.flat_st
            if "gripper_closed" in fs and tool in ("집는 중", "집음", "사용 중", "반납 중"):
                return bool(fs["gripper_closed"])
            return tool in ("집음", "사용 중", "반납 중") or self.v2_scraper()
        # 12-28 chan (사용자 "블록포설이랑 단차 보수 할때 집는 장비들 … 집는 모션"): 작업 노드가 설치 중 땅을 고르려고 직접
        #   스크래퍼·다짐판을 쥘 때(동작 글자 + 그리퍼), 07 부분 보수가 밀기·다지기 할 때도 손에 그림 (팔은 실제 관절값을 따라감)
        place_tool = P.ToolTrack()

        def _job_tool():
            st = getattr(node, "status", None) or {}
            t = place_tool.update(st.get("action"), st.get("gripper_closed"))
            r = node.repair_msgs[-1] if node.repair_msgs and time.time() - node.repair_time < 6.0 else None
            return P.repair_tool(r) or t
        view3d.SCRAPER_SOURCE = lambda: _scraper_held() or _job_tool() == "scraper"
        # 12-16 chan: 다짐판 = 다짐판 노드가 실제로 쥐었다고 알린 동안(holding)만 손에, 아니면 거치대에
        view3d.TAMPER_SOURCE = lambda: bool(node.tamp_st.get("holding")) or _job_tool() == "tamp"
        # 12-28 chan: 3장씩 쌓는 적재대 더미 (찾은 자리) / 07 부분 보수가 빼 둔 블록 → 실좌표 3D 탭 모두에
        view3d.PILES_SOURCE = lambda: ((getattr(node, "status", None) or {}).get("stock") or {}).get("piles")

        view3d.ASIDE_SOURCE = lambda: node.repair_aside
        # 12-16 ④ 롤러: 검사 노드가 보내는 roller.held (준혁 inspect_node, 찬형이 상태만 더함). 검사 소식이 끊기면 받침에
        view3d.ROLLER_SOURCE = lambda: bool(((node.insp_meas or {}).get("roller") or {}).get("held")) \
            and time.time() - node.insp_time < P.INSPECT_LINK_TIMEOUT
        def _grip_closed():
            ts = node.tamp_st                     # 12-16: 다짐판 노드가 판을 다루는 동안은 그 노드의 gripper_closed
            if ts.get("state") == "running" and "gripper_closed" in ts:
                return bool(ts["gripper_closed"])
            # 12-15: 평탄화 노드가 스크래퍼를 다루는 동안(tool 보관 아님)은 평탄화 노드 gripper_closed, 그 밖엔 작업 노드 값
            fs = node.flat_st
            if "gripper_closed" in fs and fs.get("tool") not in (None, "보관"):
                return bool(fs["gripper_closed"])
            if _job_tool():                       # 12-28 chan: 작업 노드·보수가 도구를 쥔 동안은 다묾
                return True
            return bool((getattr(node, "status", None) or {}).get("gripper_closed"))
        view3d.GRIP_SOURCE = _grip_closed
        self.role = None          # 로그인 역할 (None = 로그인 안 함)
        self.last = {}            # 로그용 이전 값
        self.alarm_key = None
        # 12-23 chan (리뷰 1~5·10·12~16): 공통 잠금·요청 대기 상태
        self.closing = False      # 창 닫는 중: 새 명령·팝업 안 만듦
        # 계획 요청 번호 (작업 노드가 plan_result.req 로 돌려줌). 12-29 chan (버그 11): HMI 를 다시 켜도 지난 번호와 안 겹치게 시각에서 시작
        self.plan_req = int(time.time() * 1000) % 10**9
        # 12-30 chan (2차 점검 11): 같은 밀리초에 켠 HMI 두 개는 번호가 겹쳤음 → HMI 마다 무작위 표시를 붙여 보냄
        import uuid
        self.plan_sess = uuid.uuid4().hex[:8]
        self.plan_wait = None     # {"req", "t", "then": None|"start"|"fresh", "sent_pr"} 계획 답 기다리는 중
        self.insp_pending = None  # {"area", "t", "seq0"} 검사 요청을 보냈고 검사 노드가 아직 시작 안 함
        self.insp_manual = False
        self.insp_local = None
        self.depth = DepthStore()   # 12-28 chan: ④ 깊이 결과 (인도마다 마지막 파일)
        self.depth_res = ([], 0)    # AR 용 (결과들, 인도 칸 수)
        self.insp_ignore = None   # 새 계획 직전의 검사 결과 (seq, area) → 새 계획에 안 섞음
        self.stock_sent_t = 0.0   # 재고 측정 요청 시각 (노드가 measuring 을 보내기 전 겹침 방지)
        self.notice_seen = None   # 12-24 chan: 마지막으로 띄운 작업 노드 알림 id
        self.alarm_shown = {}     # 출처(task/inspect) → 팝업을 띄운 (출처, id). 같은 알람은 다시 안 띄움
        self.cur_alarms = {}      # 출처 → 지금 알람
        self.stt_token = 0        # 12-23 chan (리뷰 17): 음성 요청 번호 (늦게 끝난 인식이 다른 창·상태에 적용되지 않게)
        self.popups = {}          # 종류별로 떠 있는 팝업 (alarm / link / done)
        self.pending_popups = {}  # 12-23 chan: 로그인 창이 떠 있는 동안 미룬 팝업 (닫히면 띄움)
        self.setWindowTitle("M0609 보도블럭 자동 시공 HMI")
        self.resize(1360, 900)
        self.setFont(QFont(FONT, 10))

        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.addLayout(self.build_top())
        v.addLayout(self.build_stages())
        mid = QHBoxLayout()
        # 12-24 chan (사용자 "전체화면 왜 망가졌니"): 왼쪽·오른쪽 칸이 늘어나 창 최소 높이가 1050 으로 화면(쓸 수 있는 1011)보다
        #   커져서, 전체화면·최대화에서 글자가 겹치고 잘렸음 → 두 칸을 세로 스크롤 영역에 넣음 (모자라면 스크롤, 겹치지 않음)
        mid.addWidget(self.scroll_col(self.build_left()), 0)
        mid.addWidget(self.build_center(), 1)
        mid.addWidget(self.scroll_col(self.build_right()), 0)
        v.addLayout(mid, 1)
        v.addWidget(self.build_log(), 0)
        self.plan_dlg = None
        self.build_mic()

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        # 12-29 chan: 자동 로그아웃 (auth.IDLE_LOGOUT_MIN 분 동안 입력 없으면). 입력은 앱 전체 이벤트 필터로 봄
        self.last_input = time.time()
        self.idle_timer = QTimer(self)
        self.idle_timer.timeout.connect(self.idle_check)
        self.idle_timer.start(5000)
        self.guard_timer = QTimer(self)          # 사전 차단 감시 20 Hz
        self.guard_timer.timeout.connect(self.guard_tick)
        self.guard_timer.start(50)
        self.hb_timer = QTimer(self)             # 작업 노드에 HMI 연결 신호 (끊기면 일시정지 E14)
        self.hb_timer.timeout.connect(lambda: self.node.send("heartbeat"))
        self.hb_timer.start(int(P.HEARTBEAT_SEC * 1000))
        self.insp_queue, self.insp_started, self.insp_tol = [], False, None   # [단차 검사] 남은 인도 (12-18)
        self.log("INFO", "HMI 시작")

    # ---------------------------------------------------------------- 화면 구성
    @staticmethod
    def scroll_col(layout):
        """12-24 chan: 옆 칸 레이아웃 → 세로 스크롤 영역 (가로 스크롤 없음, 너비는 내용에 맞춤)."""
        w = QWidget()
        w.setLayout(layout)
        # 12-30 chan (사용자 "양쪽에 알람이랑 사용자 쪽에 스크롤 … 화면 하나에 다 들어오게"): 칸 사이·안쪽 여백을 줄여
        #   바쁜 상태(계획 여러 줄·알람 버튼)에서도 1920x1011 에 스크롤 없이 들어가게. 스크롤 영역은 더 작은 화면용으로만 남김
        layout.setSpacing(4)
        layout.setContentsMargins(0, 0, 0, 0)
        for gb in w.findChildren(QGroupBox):
            if gb.layout() is not None:
                gb.layout().setContentsMargins(6, 4, 6, 4)
                gb.layout().setSpacing(3)
        sa = QScrollArea()
        sa.setWidget(w)
        sa.setWidgetResizable(True)
        sa.setFrameShape(QFrame.NoFrame)
        sa.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        sa.setMinimumWidth(w.sizeHint().width() + sa.verticalScrollBar().sizeHint().width())
        return sa

    def toggle_fullscreen(self):
        """12-24 chan (사용자 "전체화면 버튼"): F11 과 같음."""
        self.setWindowState(self.windowState() ^ Qt.WindowFullScreen)
        self.btn_full.setText("창 모드" if self.isFullScreen() else "전체 화면")

    def build_top(self):
        h = QHBoxLayout()
        title = QLabel("보도블럭 자동 시공")
        title.setFont(QFont(FONT, 18, QFont.Bold))
        self.lbl_state = QLabel("-")
        self.lbl_state.setFont(QFont(FONT, 15, QFont.Bold))
        self.lbl_state.setAlignment(Qt.AlignCenter)
        self.lbl_state.setMinimumWidth(240)
        self.led_task, self.led_robot = Led("작업 노드"), Led("로봇")
        self.btn_estop = QPushButton("비상정지")
        self.btn_estop.setMinimumSize(170, 60)
        self.btn_estop.setFont(QFont(FONT, 16, QFont.Bold))
        self.btn_estop.setStyleSheet("QPushButton { background: #c0392b; color: white; border-radius: 30px; }"
                                     "QPushButton:pressed { background: #922b21; }")
        self.btn_estop.clicked.connect(lambda: self.cmd("estop", "WARN", "비상정지"))
        for w in (title,):
            h.addWidget(w)
        h.addStretch(1)
        self.lbl_eta_top = QLabel("")               # 12-24 chan: 남은 시간·끝 시각 (자세한 건 ③ 설치 탭)
        self.lbl_eta_top.setFont(QFont(FONT, 13, QFont.Bold))
        self.btn_full = QPushButton("전체 화면")          # 12-24 chan (사용자 "전체화면 버튼"): F11 도 됨
        self.btn_full.setToolTip("전체 화면 켜기·끄기 (F11)")
        self.btn_full.setMinimumHeight(40)
        self.btn_full.clicked.connect(self.toggle_fullscreen)
        for w in (self.lbl_eta_top, self.lbl_state, self.led_task, self.led_robot, self.btn_full, self.btn_estop):
            h.addWidget(w)
        return h

    def build_stages(self):
        h = QHBoxLayout()
        self.stage_lbls = []
        names = [f"{'①②③④'[i]} {n}" for i, n in enumerate(P.STAGES)] + ["완료"]
        for i, n in enumerate(names):
            l = QLabel(n)
            l.setAlignment(Qt.AlignCenter)
            l.setMinimumHeight(36)
            l.setFont(QFont(FONT, 12, QFont.Bold))
            h.addWidget(l, 1)
            self.stage_lbls.append(l)
            if i < len(names) - 1:
                arrow = QLabel("➜")
                arrow.setStyleSheet("color: #909497; font-size: 18px;")
                h.addWidget(arrow)
        return h

    def build_left(self):
        v = QVBoxLayout()
        # 사용자 (2026-12-14): 왼쪽 맨 위. 그 아래 시공 계획 (기준 보정 칸은 없앰: 작업 노드가 고정값만 써서 실제로 재지 않았음)
        g0 = QGroupBox("사용자")
        h0 = QHBoxLayout(g0)
        self.lbl_user = QLabel("로그인 안 됨")
        self.lbl_user.setFont(QFont(FONT, 12, QFont.Bold))
        self.btn_login = QPushButton("로그인")
        self.btn_login.clicked.connect(self.login_toggle)
        h0.addWidget(self.lbl_user, 1)
        h0.addWidget(self.btn_login)
        v.addWidget(g0)

        # 12-23 chan (사용자 "시공계획 좌상단걸 없애고 버튼으로 눌러서 팝업"): 칸·콤보 대신 요약 + [시공 계획] 버튼 → PlanEditor 창
        g = QGroupBox("시공 계획")
        gv = QVBoxLayout(g)
        self.plan_draft = dict(area="upper", rows=P.PLAN_ROWS, cols=P.PLAN_COLS, pattern="1",
                               patterns={"upper": {"id": "1", "code": ""}}, passes=P.FLAT_DEF_PASSES, tol=1.0,
                               flat_mode="precise", steps=[True] * len(P.STAGES), flat_force=FLAT_FORCE_FIXED)
        self.lbl_plan = QLabel("-")
        self.lbl_plan.setWordWrap(True)
        self.lbl_plan.setTextFormat(Qt.RichText)
        gv.addWidget(self.lbl_plan)
        self.btn_plan = QPushButton("시공 계획 짜기 · 적용")
        self.btn_plan.setMinimumHeight(34)
        self.btn_plan.clicked.connect(self.apply_plan)
        gv.addWidget(self.btn_plan)
        self.update_need()
        v.addWidget(g)

        g3 = QGroupBox("운전 (자동)")
        grid = QGridLayout(g3)
        self.btn_start = self.big_button("시작", "#28b463", self.start_clicked)
        self.btn_pause = self.big_button("일시정지", "#d4ac0d", lambda: self.cmd("pause", "INFO", "일시정지"))
        self.btn_resume = self.big_button("재개", "#2e86c1", self.resume_clicked)
        self.btn_stop = self.big_button("정지", "#7f8c8d", lambda: self.cmd("stop", "INFO", "정지"))
        grid.addWidget(self.btn_start, 0, 0)
        grid.addWidget(self.btn_pause, 0, 1)
        grid.addWidget(self.btn_resume, 1, 0)
        grid.addWidget(self.btn_stop, 1, 1)
        self.btn_reset = QPushButton("비상정지 해제")
        self.btn_reset.clicked.connect(lambda: self.cmd("reset", "WARN", "비상정지 해제"))
        grid.addWidget(self.btn_reset, 2, 0, 1, 2)
        self.lbl_hint = QLabel("")
        self.lbl_hint.setWordWrap(True)
        self.lbl_hint.setStyleSheet("color: #5d6d7e;")
        self.lbl_hint.setFont(QFont(FONT, 9))
        self.lbl_hint.setMinimumHeight(30)              # 12-30 chan: 48 → 30 (한 화면에, 두 줄까지)
        self.lbl_hint.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        grid.addWidget(self.lbl_hint, 3, 0, 1, 2)
        v.addWidget(g3)

        g4 = QGroupBox("속도 · 수동")
        gl = QGridLayout(g4)
        self.sl_speed = QSlider(Qt.Horizontal)
        self.sl_speed.setRange(10, 100)
        self.sl_speed.setSingleStep(10)
        self.sl_speed.setPageStep(10)
        self.sl_speed.setValue(100)
        self.lbl_speed = QLabel("100 %")
        self.sl_speed.valueChanged.connect(lambda x: self.lbl_speed.setText(f"{x} %"))
        self.sl_speed.sliderReleased.connect(self.send_speed)
        self.sl_speed.setObjectName("speed")
        gl.addWidget(QLabel("속도"), 0, 0)
        gl.addWidget(self.sl_speed, 0, 1)
        gl.addWidget(self.lbl_speed, 0, 2)
        self.btn_home = QPushButton("홈")
        self.btn_gopen = QPushButton("그리퍼 열기")
        self.btn_gclose = QPushButton("닫기")
        self.btn_home.setToolTip("홈 위치로 이동 (대기·정지·완료 상태에서만)")
        self.btn_home.clicked.connect(lambda: self.cmd("control", "INFO", "수동: 홈 복귀", command="home"))
        self.btn_gopen.clicked.connect(lambda: self.cmd("control", "INFO", "수동: 그리퍼 열기", command="gripper_open"))
        self.btn_gclose.clicked.connect(lambda: self.cmd("control", "INFO", "수동: 그리퍼 닫기", command="gripper_close"))
        gl.addWidget(self.btn_home, 1, 0)
        gl.addWidget(self.btn_gopen, 1, 1)
        gl.addWidget(self.btn_gclose, 1, 2)
        self.btn_joint = QPushButton("관절 조작")      # 2026-12-14: J1~J6 슬라이더 창
        self.btn_joint.setToolTip("J1~J6 각도를 슬라이더로 조작하는 창을 엽니다 (관리자, 대기·정지·완료 상태에서만)")
        self.btn_joint.clicked.connect(self.open_joint)
        gl.addWidget(self.btn_joint, 2, 0, 1, 3)
        v.addWidget(g4)

        # 12-23 chan (사용자 "첫 화면에 각 공정 개별로 돌릴 수 있게 버튼들 추가"): ①~④ 하나씩.
        #   ① 재고 측정·④ 단차 검사는 기존 버튼 그대로 (각 노드에 요청), ② 평탄화·③ 블록 설치는 작업 노드에 run_stage
        g5 = QGroupBox("공정 하나만 실행")
        g5l = QGridLayout(g5)
        self.btn_stock = QPushButton("① 재고 측정")
        self.btn_stock.setToolTip("적재대 블록 개수를 셉니다 (대기·정지·완료 상태에서만)")
        self.btn_stock.clicked.connect(self.request_stock)
        self.btn_run_flat = QPushButton("② 평탄화")
        self.btn_run_flat.setToolTip("적용한 계획대로 바닥 평탄화 + 다지기만 합니다 (계획 적용 뒤, 대기·정지·완료 상태)")
        self.btn_run_flat.clicked.connect(lambda: self.run_stage(1))
        self.btn_run_place = QPushButton("③ 블록 설치")
        self.btn_run_place.setToolTip("적용한 계획의 패턴대로 블록 설치만 합니다 (계획 적용 뒤, 대기·정지·완료 상태)")
        self.btn_run_place.clicked.connect(lambda: self.run_stage(2))
        self.btn_insp = QPushButton("④ 단차 검사")
        self.btn_insp.setToolTip("단차 검사 노드가 설치한 블록 윗면을 눌러 높이를 잽니다 (대기·정지·완료 상태에서만)")
        self.btn_insp.clicked.connect(self.request_inspect)
        for i, b in enumerate((self.btn_stock, self.btn_run_flat, self.btn_run_place, self.btn_insp)):
            g5l.addWidget(b, i // 2, i % 2)
        v.addWidget(g5)
        v.addStretch(1)
        for w in (g0, g, g3, g4):
            w.setFixedWidth(250)
        return v

    def build_center(self):
        self.tabs = QTabWidget()
        self.tabs.setFont(QFont(FONT, 11))

        # ① 적재대
        w = QWidget(); l = QVBoxLayout(w)
        self.stock_view = DualView(StockView(), lambda: (RealStock3D or Stock3D)(), lambda: self.make_ar("stock"))
        l.addWidget(self.stock_view, 1)
        self.lbl_stock = QLabel("-"); self.lbl_stock.setFont(QFont(FONT, 12, QFont.Bold))
        l.addWidget(self.lbl_stock)
        self.tabs.addTab(w, "① 적재대")

        # ② 평탄화
        w = QWidget(); l = QVBoxLayout(w)
        # 12-15 사용자: 위 절반 = 기존 그림, 아래 절반 = 2D 자갈 단면 / 3D 등고선 높이 지도 (등각 시점)
        # 12-29 chan (사용자 "평탄화 AR 2D 3D 화면 구성 반영"): v2 화면 (flat_v2.py). 예전 회차 칸·정밀 σ 그림 대신
        from paving_hmi.flat_v2 import FlatV2Panel2D, FlatV2Panel3D, V2State, load_beds
        self.flat_v2, self.flat_beds = V2State(), load_beds()
        self.flat_view = DualView(FlatV2Panel2D(), lambda: FlatV2Panel3D(), lambda: self.make_ar("flat"))
        l.addWidget(self.flat_view, 1)
        self.tabs.addTab(w, "② 평탄화")

        # ③ 설치
        w = QWidget(); l = QVBoxLayout(w)
        self.place_view = DualView(GridView("시공 계획을 적용하세요"), lambda: (RealPlace3D or Place3D)("시공 계획을 적용하세요"),
                                   lambda: self.make_ar("place"))
        l.addWidget(self.place_view, 1)
        l.addWidget(self.legend([(CELL_COLOR[k], t) for k, t in [
            (P.CELL_WAIT, "대기"), (P.CELL_DOING, "작업 중"), (P.CELL_DONE, "완료"),
            (P.CELL_FAIL, "실패"), (P.CELL_SKIP, "건너뜀")]]))
        self.progress = QProgressBar(); self.progress.setFormat("%v / %m 칸  (%p%)")
        l.addWidget(self.progress)
        self.lbl_place = QLabel("-")
        l.addWidget(self.lbl_place)
        self.lbl_eta = QLabel("남은 시간: -")         # 12-24 chan
        self.lbl_eta.setFont(QFont(FONT, 12, QFont.Bold))
        l.addWidget(self.lbl_eta)
        self.tabs.addTab(w, "③ 설치")

        # ④ 단차
        w = QWidget(); l = QVBoxLayout(w)
        self.insp_view = DualView(InspectPanel2D(GridView("설치 후 검사합니다")),
                                  lambda: InspectPanel3D((RealInspect3D or Inspect3D)("설치 후 검사합니다")),
                                  lambda: self.make_ar("inspect"))
        l.addWidget(self.insp_view, 1)
        l.addWidget(self.legend([(GRAY, "미검사"), (GREEN, "합격"), (RED, "불합격"), (ACCEPT_C, "통과(작업자)"),
                                 (MEASFAIL_C, "측정 실패"), (DARK, "미설치"), (REPAIR_C, "부분 보수 중")]))
        self.lbl_insp = QLabel("-"); self.lbl_insp.setFont(QFont(FONT, 12, QFont.Bold))
        l.addWidget(self.lbl_insp)
        # 12-23 chan (노션 H-3 작업자 요청 전달 / P-2 재측정 분기): 고른 칸만 다시 검사
        hl = QHBoxLayout()
        self.btn_reinsp_fail = QPushButton("불합격·측정 실패 칸 재검사")
        self.btn_reinsp_fail.clicked.connect(lambda: self.request_reinspect(None))
        self.ed_reinsp = QLineEdit(); self.ed_reinsp.setPlaceholderText("칸 번호 (예: 3, 7, 15)")
        self.btn_reinsp_sel = QPushButton("입력한 칸 재검사")
        self.btn_reinsp_sel.clicked.connect(lambda: self.request_reinspect(self.ed_reinsp.text()))
        self.btn_repair = QPushButton("부분 보수 (로봇)")         # 12-28 chan: 07 부분 보수
        self.btn_repair.clicked.connect(lambda: self.ask_repair(None))
        self.btn_repair_stop = QPushButton("보수 멈춤")
        self.btn_repair_stop.clicked.connect(self.stop_repair)
        for w_ in (self.btn_reinsp_fail, self.ed_reinsp, self.btn_reinsp_sel, self.btn_repair, self.btn_repair_stop):
            hl.addWidget(w_)
        l.addLayout(hl)
        # 12-28 chan (사용자 "검사 회차별 이력은 DB열람으로 가야하지 않냐?"): ④ 탭의 "검사 회차별 이력" 표(12-23, H-4)는 지움.
        #   같은 값을 db_logger 가 inspect_rounds 에 남기고 [DB 열람] → "검사 회차" 에서 봄. 그 자리는 높이 지도에 줌.
        self.tabs.addTab(w, "④ 단차 검사")
        return self.tabs

    def build_right(self):
        v = QVBoxLayout()
        g3 = QGroupBox("알람")                       # 가장 중요하므로 맨 위
        self.alarm_box = QVBoxLayout(g3)
        self.lbl_alarm = QLabel("알람 없음")
        self.lbl_alarm.setWordWrap(True)
        self.lbl_alarm.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.lbl_alarm.setFixedHeight(76)               # 12-14 사용자: 글자가 너무 작음 → 9 → 12pt, 제목 14pt 굵게. 12-24 chan: 140 → 96 (전체화면에서 안전 감시까지 한 화면에)
        self.lbl_alarm.setFont(QFont(FONT, 12))
        self.lbl_alarm.setTextFormat(Qt.RichText)
        self.alarm_box.addWidget(self.lbl_alarm)
        self.alarm_btns = QHBoxLayout()
        self.alarm_box.addLayout(self.alarm_btns)
        g3.setMinimumHeight(110)                        # 12-24 chan: 210 → 150, 12-30: 150 → 110·글자 칸 96 → 76 (한 화면에)
        v.addWidget(g3)

        g = QGroupBox("로봇 상태")
        f = QFormLayout(g)
        self.lbl_robot, self.lbl_action, self.lbl_height = QLabel("-"), QLabel("-"), QLabel("-")
        self.lbl_action.setWordWrap(True)
        self.lbl_joint = QLabel("-"); self.lbl_joint.setFont(QFont("Monospace", 9))   # J1~J3 / J4~J6 두 줄
        f.addRow("로봇", self.lbl_robot)
        f.addRow("현재 동작", self.lbl_action)
        # 12-23 chan (노션 H-2 진행 상황과 불량 위치 표시): 지금 무엇을 기다리는지, 문제 칸이 어디인지
        self.lbl_wait, self.lbl_problem = QLabel("-"), QLabel("-")
        for w_ in (self.lbl_wait, self.lbl_problem):
            w_.setWordWrap(True)
        # 12-24 chan (사용자 "현재 동작이랑 대기 사유란 2줄 넘어가면 잘림"): 칸이 세로로 눌려 줄이 겹쳤음 (창 최소 높이 > 화면).
        #   오른쪽 칸을 스크롤 영역에 넣었고, 여기선 줄 수만큼 높이를 꼭 갖게 + 글자를 끌어 복사·전체는 툴팁
        for w_ in (self.lbl_action, self.lbl_wait, self.lbl_problem):
            w_.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
            w_.setAlignment(Qt.AlignLeft | Qt.AlignTop)
            w_.setTextInteractionFlags(Qt.TextSelectableByMouse)
        f.setRowWrapPolicy(QFormLayout.DontWrapRows)
        f.setFieldGrowthPolicy(QFormLayout.ExpandingFieldsGrow)
        f.addRow("대기 사유", self.lbl_wait)
        f.addRow("문제 칸", self.lbl_problem)
        f.addRow("툴 높이", self.lbl_height)
        f.addRow("관절 (°)", self.lbl_joint)
        self.lbl_grip = QLabel("-")
        f.addRow("그리퍼·속도", self.lbl_grip)
        v.addWidget(g)

        # 힘 (2026-12-14): 안전 감시가 20 Hz 로 읽는 두산 툴 힘을 상시 그린다. 값 = |F - 기준값| (축별로 뺀 뒤 크기).
        #   기준값(영점) = 아무것도 안 누를 때의 힘 (툴·쥔 물건 무게, 센서 치우침). 잡는 때: 처음 값을 받을 때,
        #   공정 단계가 바뀔 때 (쥔 물건이 바뀜), [영점] 버튼. 두산 패키지가 없으면 예전처럼 작업 노드가 보내는 접촉 힘.
        g2 = QGroupBox("힘 (상시 측정, 기준값 뺀 값)")
        l2 = QVBoxLayout(g2)
        self.graph = ForceGraph()
        l2.addWidget(self.graph)
        h2 = QHBoxLayout()
        self.lbl_force = QLabel("-")
        h2.addWidget(self.lbl_force, 1)
        self.btn_fzero = QPushButton("영점")
        self.btn_fzero.setToolTip("지금 힘을 기준값으로 (아무것도 누르지 않을 때 누르세요)")
        self.btn_fzero.clicked.connect(lambda: self.force_rezero("작업자 [영점]"))
        h2.addWidget(self.btn_fzero)
        l2.addLayout(h2)
        self.force_zero, self.force_seen, self.force_zero_why = None, 0.0, "처음 값"

        g4 = QGroupBox("안전 감시 (두산 충돌 판정 전에 먼저 정지)")
        gl = QGridLayout(g4)
        self.chk_guard = QCheckBox("감시")
        self.chk_guard.setChecked(True)
        self.chk_guard.toggled.connect(self.guard_enable)
        self.sp_gforce = self.dspin(5, 300, self.node.guard.force_stop, " N")
        self.sp_gtorque = self.dspin(1, 200, self.node.guard.torque_stop, " Nm")
        self.sp_gforce.valueChanged.connect(lambda x: setattr(self.node.guard, "force_stop", x))
        self.sp_gtorque.valueChanged.connect(lambda x: setattr(self.node.guard, "torque_stop", x))
        self.lbl_guard = QLabel("-")
        self.lbl_gval = QLabel("-")
        self.lbl_gval.setFont(QFont("Monospace", 9))
        self.btn_rearm = QPushButton("재무장")
        self.btn_rearm.clicked.connect(self.guard_rearm)
        self.btn_safe_reset = QPushButton("안전 정지 해제")
        self.btn_safe_reset.clicked.connect(self.guard_safe_reset)
        gl.addWidget(self.chk_guard, 0, 0)
        gl.addWidget(self.lbl_guard, 0, 1, 1, 3)
        gl.addWidget(QLabel("툴 힘 정지"), 1, 0)
        gl.addWidget(self.sp_gforce, 1, 1)
        gl.addWidget(QLabel("외력 정지"), 1, 2)
        gl.addWidget(self.sp_gtorque, 1, 3)
        gl.addWidget(self.lbl_gval, 2, 0, 1, 4)
        gl.addWidget(self.btn_rearm, 3, 0, 1, 2)
        gl.addWidget(self.btn_safe_reset, 3, 2, 1, 2)
        v.addWidget(g4)
        v.addWidget(g2, 1)       # 12-24 chan: 힘 그래프를 안전 감시 아래로. 12-30: 남는 높이는 그래프가 가짐 (모자라면 줄어듦)
        for w in (g, g2, g3, g4):
            w.setFixedWidth(340)
        return v

    def build_log(self):
        g = QGroupBox("로그")
        v = QVBoxLayout(g)
        h = QHBoxLayout()
        h.addWidget(QLabel("표시"))
        self.cb_level = QComboBox()
        self.cb_level.addItems(["전체", "WARN 이상", "ERROR만"])
        self.cb_level.currentIndexChanged.connect(self.redraw_log)
        h.addWidget(self.cb_level)
        h.addStretch(1)
        self.btn_db = QPushButton("DB 열람")             # 12-23 chan (사용자 "DB 열람 버튼 하나 만들어놔라, HMI에도")
        self.btn_db.setToolTip("DB 기록(paving.db)을 읽기 전용으로 봄: 작업·알람·이벤트·블록 결과·공정 시간·로봇 값")
        self.btn_db.clicked.connect(self.open_db)
        h.addWidget(self.btn_db)
        v.addLayout(h)
        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setFixedHeight(44)   # 12-15 96 → 44: 창 최소 높이가 화면보다 커서 최대화가 안 됐음 (사용자 "로그 크기를 줄여"). 64 로는 실제 창 최소 1012 > 쓸 수 있는 1011 이라 여전히 안 됨
        v.addWidget(self.txt_log)
        self.logs = deque(maxlen=1000)    # 12-23 chan (리뷰 20): 끝없이 쌓이지 않게
        self.txt_log.document().setMaximumBlockCount(300)
        return g

    def open_db(self):
        from paving_hmi.db_view import DbViewer
        if getattr(self, "db_dlg", None) is None:
            self.db_dlg = DbViewer(self)
        else:
            self.db_dlg.reload()
        self.db_dlg.show(); self.db_dlg.raise_()

    # 작은 도우미
    def spin(self, lo, hi, val):
        s = QSpinBox(); s.setRange(lo, hi); s.setValue(val)
        return s

    def dspin(self, lo, hi, val, suffix, step=1.0):
        s = QDoubleSpinBox(); s.setRange(lo, hi); s.setValue(val); s.setSuffix(suffix); s.setSingleStep(step)
        return s

    def legend(self, items):
        w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0)
        for color, text in items:
            l = QLabel(f"  {text}  ")
            l.setStyleSheet(f"background: {color}; border-radius: 4px;")
            h.addWidget(l)
        h.addStretch(1)
        return w

    def big_button(self, text, color, slot):
        b = QPushButton(text)
        b.setMinimumHeight(40)
        b.setFont(QFont(FONT, 13, QFont.Bold))
        b.setStyleSheet(f"QPushButton {{ background: {color}; color: white; border-radius: 8px; }}"
                        "QPushButton:disabled { background: #d5d8dc; color: #909497; }")
        b.clicked.connect(slot)
        return b

    # ---------------------------------------------------------------- 동작
    # ---- 12-23 chan (리뷰 1·5·6): 공통 잠금
    def insp_more(self):
        """12-30 chan: 이번 ④ 요청에 아직 남은 인도가 있는지 (대기열 또는 보냈는데 시작 확인 전). 앞 인도가 끝난 순간 다음 인도를
        바로 보내 대기열은 비어도 insp_pending 이 남아 있음 → 둘 다 봄 (예전엔 대기열만 봐서 한쪽 끝나면 완료 팝업이 떴음)."""
        return bool(getattr(self, "insp_queue", None) or getattr(self, "insp_pending", None))

    def insp_busy(self):
        m = self.node.insp_meas or {}
        return bool(self.insp_queue or self.insp_pending
                    or (self.inspect_alive() and m.get("state") in ("measuring", "deciding")))

    def stock_busy(self):
        m = self.node.stock_meas or {}
        # 12-29 chan (버그 20): 요청 뒤에는 '이번 요청의' 끝(요청 때와 다른 seq 의 done)이 와야 풀림. 지난 done 은 안 침
        fresh_done = m.get("state") == "done" and m.get("seq") != getattr(self, "stock_seq0", None)
        return (time.time() - self.stock_sent_t < 5.0 and not (self.stock_alive() and fresh_done)) \
            or (self.stock_alive() and m.get("state") == "measuring")

    def interlock(self, kind):
        """kind: task(시작·공정·계획) / manual(홈·관절) / gripper(그리퍼 열기·닫기) / inspect / stock. (가능, 이유).
        12-31 chan (사용자 "두산 안전정지 걸릴 때 그리퍼 열기 닫기 버튼만 살려줘"): gripper 는 두산 안전 정지만 통과
        (RG2 는 두산 동작 명령이 아니라 그리퍼 쪽으로 바로 감, 팔은 안 움직임). 사전 정지·CCTV·연결 없음 등 나머지 잠금은 그대로.
        로봇을 움직이는 것끼리 겹치지 않게: 작업 노드 운전·수동, HMI 가 맡긴 검사·재고, 계획 답 대기, 안전 정지·사전 정지."""
        if self.closing:
            return False, "HMI 종료 중"
        if getattr(self, "cctv_on", False):            # 12-30 사용자 "전부 막아 자동때처럼": 사람이 있는 동안 수동 동작도 모두 막음
            return False, f"CCTV 접근 경고 중 ({P.CCTV_ALARM}) → 사람이 나간 뒤 다시"
        g = self.node.guard
        if g.available and g.is_fault() and kind != "gripper":
            return False, "두산 안전 정지 상태: 먼저 [안전 정지 해제]"
        if g.tripped:
            return False, "사전 정지 상태: 원인 확인 뒤 [재무장]"
        if g.available and g.enabled and not g.connected():
            return False, "로봇 상태 응답 없음 (안전 감시가 유효하지 않음)"
        if self.plan_wait and self.plan_wait.get("then"):
            return False, "계획 적용 답을 기다리는 중"
        s = self.node.status if time.time() - self.node.status_time < LINK_TIMEOUT else None
        if s is None:
            return False, "작업 노드 연결 없음 (로봇을 같이 쓰는지 알 수 없어 막음)"
        if s.get("manual"):
            return False, f"수동 동작 중: {s['manual']}"
        # 12-29 chan (버그 07): 실물 작업 노드는 수동 이동 중에도 manual 을 안 보냄 → 관절이 실제로 움직이면 막음
        if kind != "repair" and s.get("state") in P.MANUAL_STATES and (self.robot_moving() or self.manual_busy(s)):
            return False, "로봇이 움직이는 중 (수동 동작이 끝난 뒤 다시)"
        # 12-29 chan (버그 03): 부분 보수 요청부터 끝 확인까지는 다른 동작을 안 받음
        if kind != "repair" and self.repair_running():
            return False, "부분 보수 중"
        if kind == "repair":
            if self.robot_moving():
                return False, "로봇이 움직이는 중"
            if s.get("state") not in P.MANUAL_STATES:
                return False, "작업 노드가 일하는 중"
        if kind in ("manual", "gripper", "inspect", "stock") and s.get("state") not in P.MANUAL_STATES:
            return False, "작업 노드가 일하는 중"
        if kind != "inspect" and self.insp_busy():
            return False, "단차 검사 중"
        if kind != "stock" and self.stock_busy():
            return False, "재고 측정 중"
        if kind == "inspect" and self.insp_busy():
            return False, "단차 검사 중"
        if kind == "stock" and self.stock_busy():
            return False, "재고 측정 중"
        return True, ""

    def robot_moving(self):
        """12-29 chan (버그 07): 관절 속도가 0.5 °/s 넘으면 움직이는 중 (관절 값이 1초 안에 들어올 때만 판단)."""
        jv = self.node.guard.jvel
        fresh = self.node.joint_deg is not None and time.time() - self.node.joint_time < LINK_TIMEOUT
        return bool(fresh and jv and max(abs(x) for x in jv) > 0.5)

    def check_lock(self, kind, what):
        ok, why = self.interlock(kind)
        if not ok:
            self.log("WARN", f"{what} 안 됨: {why}")
        return ok

    def stop_all(self, why, estop=False):
        """12-23 chan (리뷰 5·10): 정지·비상정지·안전 정지·두산 오류·끊김·종료·로그아웃 공통.
        HMI 가 맡긴 검사·재고를 취소하고, 남은 검사 대기열·검사 요청 대기·계획 뒤 예약 시작을 모두 버림."""
        self.insp_queue, self.insp_pending, self.insp_manual, self.insp_started = [], None, False, False
        if getattr(self, "auto_insp_try", None):          # 12-30 chan (2차 점검 33): 자동 ④ 다시 보내기 예약도 버림
            self.log("WARN", f"자동 ④ 단차 검사 예약 취소 ({why})")
            self.auto_insp_try = None
        if self.plan_wait and self.plan_wait.get("then"):
            self.log("WARN", f"예약된 시작 취소 ({why})")
            self.plan_wait["then"] = None
        self.stock_sent_t = 0.0
        self.node.cancel_helpers(estop=estop)
        if self.repair_running():                      # 12-29 chan (버그 02): 보수 요청 대기·진행 중이면 보수 노드에도 멈춤
            self.node.repair_req_pub.publish(String(data=json.dumps({"cmd": "stop", "seq": self.repair.get("seq")})))
            self.repair["stop_t"] = time.time()
            self.log("WARN", f"부분 보수 멈춤 요청 ({why}) → 보수 노드의 멈춤 확인을 기다림")

    def request_stock(self):
        if not self.require("재고 측정"):
            return
        if not self.check_lock("stock", "재고 측정"):
            return
        s = self.node.status
        need = s["stock"]["need"] if s and s.get("plan") else 0
        if self.stock_alive():
            self.node.request_stock(need)                   # 재고 측정 노드(paving_stock)
        else:
            self.node.send("control", command="stock_measure")   # 없으면 작업 노드가 직접 잼
        self.stock_sent_t = time.time()
        self.stock_seq0 = (self.node.stock_meas or {}).get("seq")      # 12-29 chan (버그 20)
        self.tabs.setCurrentIndex(0)
        self.log("INFO", "[사용자] 재고 측정 요청" + (f" (필요 {need}개)" if need else ""))

    def run_stage(self, i):
        """12-23 chan: 공정 하나만 (② 평탄화 / ③ 블록 설치). 작업 노드가 /paving/cmd run_stage 로 받음."""
        if not self.require(f"{P.STAGES[i]}만 실행"):
            return
        if i == 1 and not P.CAPS["run_flat"]:
            self.log("WARN", "② 평탄화만 실행은 아직 작업 노드에 구현되지 않아 꺼 두었습니다")
            return
        if not self.check_lock("task", f"{P.STAGES[i]}만 실행"):
            return
        plan = (self.node.status or {}).get("plan")
        if not plan:
            self.log("WARN", f"{P.STAGES[i]}: 시공 계획을 먼저 적용하세요")
            return
        steps = plan.get("steps") or [True] * 4
        if not steps[i]:                                  # 12-29 chan (버그 14): 계획에서 끈 공정은 단독 실행도 안 함
            self.log("WARN", f"{P.STAGES[i]}: 계획에서 꺼져 있어 실행하지 않음 (계획에서 켠 뒤 다시)")
            return
        if i == 2:
            self.log("INFO", "③만 실행: 작업 노드는 놓기 전에 ① 적재대 확인을 함께 합니다"
                     + (" (계획에 ② 평탄화가 켜져 있으면 ② 도 함께)" if steps[1] else ""))
        self.cmd("run_stage", "INFO", f"{'①②③④'[i]} {P.STAGES[i]}만 실행", stage=i)

    def request_inspect(self, only=None):
        """only (12-28 chan, 음성 "위쪽 인도만 단차 봐줘"): 'upper' / 'lower' 면 계획 인도 중 그것만. 버튼 clicked 의 bool 은 무시.
        [단차 검사]. 12-18: 설치 구역 콤보의 인도를 검사 (예전엔 area 를 안 보내 항상 위쪽 인도).
        양쪽이면 위쪽 → 아래쪽 순서로, 위쪽이 끝난 뒤 아래쪽 요청을 보냄 (검사 노드는 검사 중 요청을 무시)."""
        if not self.require("단차 검사"):
            return False
        if not self.inspect_alive():
            self.log("WARN", "단차 검사 노드 연결 없음")
            return False
        if not self.check_lock("inspect", "단차 검사"):
            return False
        if getattr(self, "cctv_on", False):                  # 12-28 chan: CCTV 침입 중에는 ④ 도 막음 ([시작]·[재개] 와 같게)
            self.log("WARN", f"[CCTV] {P.CCTV_ALARM} 사람이 나간 뒤 다시 누르세요")
            return False
        s = self.node.status
        plan = s["plan"] if s and s.get("plan") else {}
        tol = plan.get("tol")
        # 12-23 chan (A6): 작업 노드에 적용된 계획의 구역이 먼저 (콤보만 바꾸고 [계획 적용]을 안 했으면 설치 정보가 없는 인도를 굴렸음)
        area = plan.get("area") or self.plan_draft.get("area") or "upper"
        areas = P.plan_areas({"area": area})
        rc = plan["rows"] * plan["cols"] if plan.get("rows") and plan.get("cols") else 12
        sel = [a for a in areas if a == only] if only in ("upper", "lower") else []
        if only in ("upper", "lower") and not sel:
            self.log("WARN", f"단차 검사: 계획에 {P.AREAS.get(only, only)}이(가) 없습니다")
            return False
        sel = sel or areas
        if len(sel) < len(areas):
            area = sel[0]
        self.insp_queue = [(a, areas.index(a) * rc, k < len(sel) - 1, None) for k, a in enumerate(sel)]
        self.insp_started = False
        self.insp_manual = True                              # 12-23 chan (P-2): 끝나면 불합격 칸 조치를 물음
        self.insp_local = None                               # 12-23 chan (A5): 새 검사 → 화면용 결과 모음도 새로
        self.reinsp_count = {}                               # 12-29 chan (P-2): 새 전체 검사 → 칸별 재검사 횟수 처음부터
        self.send_next_inspect(tol)
        self.tabs.setCurrentIndex(3)
        self.log("INFO", f"[사용자] 단차 검사 요청: {P.AREAS.get(area, area)}" + (f" (허용 ±{tol:.1f} mm)" if tol else ""))
        return True

    def send_next_inspect(self, tol=None):
        if not self.insp_queue:
            return
        area, offset, keep, cells = self.insp_queue.pop(0)
        if tol is None:
            plan = (self.node.status or {}).get("plan") or {}
            tol = plan.get("tol")
        self.insp_tol, self.insp_started = tol, False
        m = self.node.insp_meas or {}
        self.insp_pending = {"area": area, "t": time.time(), "seq0": m.get("seq"),   # 12-23 chan (리뷰 10)
                             "count": [c + offset for c in cells] if cells else []}   # 12-29 chan (버그 16): 시작이 확인되면 셈
        self.node.request_inspect(tol, area, offset, keep, cells)
        self.log("INFO", f"단차 검사 시작 요청: {P.AREAS.get(area, area)}"
                 + (f" 칸 {', '.join(str(c + offset) for c in cells)}" if cells else ""))

    INSP_START_TIMEOUT = 8.0     # [s] 요청 뒤 검사 노드가 이 안에 시작(새 seq 또는 measuring)을 알려야 함

    def inspect_queue_tick(self):
        """양쪽 인도: 앞 인도 검사가 끝나면(done) 다음 인도 요청.
        12-23 chan (리뷰 10): 요청 → 시작 확인(같은 인도, 요청 때와 다른 seq 또는 measuring) → 끝(done) 순서로.
        요청 뒤 시작 소식이 없거나 검사 노드가 끊기면 대기열을 버리고 알림."""
        m = self.node.insp_meas or {}
        pend = self.insp_pending
        if pend:
            if not self.inspect_alive():
                self.insp_fail("단차 검사 노드 연결이 끊겼습니다")
                return
            same_area = (m.get("area") or "upper") == pend["area"]
            if m.get("refused") and m.get("seq") != pend["seq0"] and (m.get("req_area") or pend["area"]) == pend["area"]:
                # 12-30 chan (2차 점검 16): 작업 노드가 거절 (이전 결과는 그대로 둠) → 횟수 안 셈
                self.insp_fail(m.get("msg") or "검사 시작이 거절됐습니다")
                return
            if same_area and m.get("seq") != pend["seq0"] and m.get("state") not in ("measuring", "deciding") and m.get("error"):
                # 12-30 chan (2차 점검 16): 새 번호가 오류로 바로 끝남 = 시작이 거절됨 → 재검사 횟수에 안 셈
                self.insp_fail(f"검사 시작이 거절됐습니다: {m.get('msg') or m.get('error')}")
                return
            if same_area and (m.get("seq") != pend["seq0"] or m.get("state") in ("measuring", "deciding")):
                self.insp_pending = None
                self.insp_started = True
                self.reinsp_started(pend.get("count") or [])
            elif time.time() - pend["t"] > self.INSP_START_TIMEOUT:
                self.insp_fail("검사 요청에 답이 없습니다 (요청 유실 또는 검사 노드 재시작)")
                return
            else:
                return
        if self.insp_started and not self.inspect_alive():
            self.insp_fail("검사 중 단차 검사 노드 연결이 끊겼습니다")
            return
        if not self.insp_queue:
            st = (self.node.insp_meas or {}).get("state")
            if getattr(self, "insp_manual", False) and st == "done" and self.insp_started:
                self.insp_manual = False                 # 12-23 chan (P-2): HMI 가 맡긴 검사가 다 끝남 → 다음 조치 묻기
                self.tts_insp_on = False
                if not (self.node.insp_meas or {}).get("error"):
                    self.insp_finished()
            elif st in ("measuring", "deciding"):
                self.insp_started = True
            return
        st = (self.node.insp_meas or {}).get("state")
        if st in ("measuring", "deciding"):
            self.insp_started = True
        elif st == "done" and self.insp_started:
            self.insp_started = False
            if (self.node.insp_meas or {}).get("error"):
                # 12-23 chan (A4): 앞 인도가 실패로 끝났으면 다음 인도로 안 감 (롤러를 쥔 채일 수 있음. 작업 노드 흐름과 같게)
                self.insp_queue, self.insp_manual, self.tts_insp_on = [], False, False
                msg = (self.node.insp_meas or {}).get("msg") or "단차 검사 실패"
                self.log("ERROR", f"단차 검사 실패 → 다음 인도 검사 안 함: {msg}")
                self.popup("insp_fail", QMessageBox.Warning, "단차 검사 실패",
                           f"<b>{msg}</b><br><br>다음 인도는 검사하지 않았습니다.<br>롤러를 쥐고 있는지 확인하세요.",
                           [("④ 탭 보기", lambda: self.tabs.setCurrentIndex(3)),
                            ("불합격·실패 칸 재검사", lambda: self.request_reinspect(None)), ("닫기", None)])
                return
            self.send_next_inspect(self.insp_tol)

    def insp_finished(self):
        """12-30 사용자 "수동이든 자동이든 다 하고 한번만, TTS 도": HMI 가 맡긴 ④ (양쪽이면 두 인도) 가 다 끝난 때 한 번만.
        음성 한 문장 + 창 하나 (전체 시공 끝이면 시공 완료 창, 아니면 다시 볼 칸이 있을 때 그 창)."""
        s = self.node.status or {}
        seq = self.insp_said = (self.node.insp_meas or {}).get("seq")     # 늦게 오는 작업 상태 완료로 또 말하거나 띄우지 않게
        all_done = getattr(self, "tts_all_wait", False) and s.get("stage_st")
        self.tts_all_wait = False
        self.tts.say(TTS.stage_done_text(3, s) + (" 모든 공정이 끝났습니다." if all_done else ""))
        if all_done:
            self.popup_done(s)
            self.reinsp_offered = seq                  # 시공 완료 창에 다시 볼 칸이 들어감 → '다시 볼 칸' 창은 따로 안 띄움
            return
        pc = self.problem_cells()
        if pc["불합격"] or pc["측정 실패"]:
            self.offer_reinspect()
            return
        # 12-30 사용자 "설마 전부 이상없으면 알림창 안띄우니": 수동 ④ 가 모두 합격이어도 끝 창 하나
        self.reinsp_offered = seq
        ins = s.get("inspect") or {}
        dz = [abs(d) for d in ins.get("dz") or [] if d is not None]
        n_pass = sum(1 for j in ins.get("judge") or [] if j == P.J_PASS)
        self.tabs.setCurrentIndex(3)
        self.popup("insp_done", QMessageBox.Information, "단차 검사 완료",
                   f"<b>단차 검사 완료: 모두 합격</b><br><br>합격 {n_pass}칸"
                   + (f" · 기준면에서 최대 {max(dz):.2f} mm" if dz else "")
                   + "<br><br>로봇은 인도 위에 그대로 있습니다. ④ 탭에서 2D·3D·AR 로 단차를 볼 수 있습니다",
                   [("④ 단차 결과 보기", lambda: self.tabs.setCurrentIndex(3)), ("닫기", None)])

    def reinsp_started(self, nos):
        """12-29 chan (버그 16): 재검사 횟수는 그 인도 검사가 실제로 시작된 것을 본 뒤에 셈 (요청이 막히거나 유실되면 안 셈)."""
        if not hasattr(self, "reinsp_count"):
            self.reinsp_count = {}
        for n in nos:
            self.reinsp_count[n] = self.reinsp_count.get(n, 0) + 1

    def insp_fail(self, msg):
        self.log("ERROR", f"단차 검사: {msg} → 남은 인도 검사 안 함")
        self.insp_queue, self.insp_pending, self.insp_started, self.insp_manual = [], None, False, False
        self.popup("insp_fail", QMessageBox.Warning, "단차 검사 중단", f"<b>{msg}</b><br><br>남은 인도는 검사하지 않았습니다.",
                   [("④ 탭 보기", lambda: self.tabs.setCurrentIndex(3)), ("닫기", None)])

    def inspect_alive(self):
        return time.time() - self.node.insp_time < P.INSPECT_LINK_TIMEOUT

    def inspect_active(self):
        """검사 노드 결과가 있으면 그 dict (seq 0 이고 대기면 None)."""
        m = self.node.insp_meas
        if not m or (m.get("seq", 0) == 0 and m.get("state") == "idle"):
            return None
        return m

    def inspect_ask_alarm(self):
        """검사 노드 질문(ask) → 알람 패널 형식. 답은 /paving/inspect_decision 으로 보낸다."""
        m = self.inspect_active()
        a = m.get("ask") if m and self.inspect_alive() else None
        if not a:
            return None
        return {"id": a["id"], "code": a["code"], "msg": "[단차 검사] " + a["msg"], "actions": a.get("actions", []),
                "cell": a.get("cell"), "value": a.get("value"), "limit": a.get("limit"), "unit": a.get("unit") or "",
                "source": "inspect"}

    def answer(self, alarm, name):
        """알람 버튼: 작업 노드 알람이면 /paving/cmd, 단차 검사 질문이면 /paving/inspect_decision.
        12-23 chan (리뷰 4): 누른 순간 그 알람이 아직 지금 알람인지(출처·번호), 통신이 살아 있는지 다시 확인. 번호도 같이 보냄."""
        cur = (self.cur_alarms or {}).get(alarm.get("source") or "task") if alarm else None
        if not cur or cur.get("id") != alarm.get("id"):
            self.log("WARN", f"지난 알람에 대한 선택이라 보내지 않음: {P.ACTIONS.get(name, name)}")
            return
        if alarm.get("source") == "inspect" and not self.inspect_alive():
            self.log("WARN", "단차 검사 노드 연결이 없어 선택을 보내지 않음")
            return
        if alarm.get("source") != "inspect" and time.time() - self.node.status_time > LINK_TIMEOUT and name != "stop":
            self.log("WARN", "작업 노드 연결이 없어 선택을 보내지 않음")
            return
        if alarm and alarm.get("source") == "inspect":
            if name != "stop" and not self.require("단차 검사 선택", admin=False):
                return
            self.node.send_inspect_decision(alarm["id"], alarm.get("cell"), name)
            self.log("WARN", f"[사용자] 단차 검사 {str(alarm['cell']) + '번 칸' if alarm.get('cell') else '결과'}: {P.ACTIONS.get(name, name)}")
        else:
            self.cmd("action", "WARN", f"알람 처리: {P.ACTIONS.get(name, name)}", name=name, id=alarm.get("id"))

    def stock_alive(self):
        return time.time() - self.node.stock_time < P.STOCK_LINK_TIMEOUT

    def allowed(self, cmd, name=None):
        """이 명령을 지금 로그인한 역할로 보낼 수 있나. 비상정지·정지는 항상."""
        if cmd in ("estop", "stop") or (cmd == "action" and name == "stop"):
            return True
        if self.role == "admin":
            return True
        return self.role == "operator" and cmd in OPERATOR_CMDS

    def require(self, what, admin=True):
        """권한이 있으면 True. 없으면 로그만 남기고 False."""
        ok = self.role == "admin" or (not admin and self.role == "operator")
        if not ok:
            self.log("WARN", f"권한 없음: {what} ({'관리자' if admin else '작업자 이상'} 로그인 필요)")
        return ok

    def open_joint(self):
        if not self.require("관절 조작"):
            return
        if getattr(self, "joint_dlg", None) is None:
            self.joint_dlg = JointDialog(self)
        self.joint_dlg.refresh(force=True)
        self.joint_dlg.show(); self.joint_dlg.raise_()

    def cmd(self, cmd, level, text, **kw):
        stopping = cmd in ("estop", "stop") or (cmd == "action" and kw.get("name") == "stop")
        if stopping:
            self.stop_all(text, estop=cmd == "estop")        # 12-23 chan (리뷰 5): 검사·재고·대기열·예약 시작 모두
        elif self.closing:
            self.log("WARN", f"종료 중이라 안 보냄: {text}")
            return
        if not self.allowed(cmd, kw.get("name")):
            self.log("WARN", f"권한 없음: {text} ({'로그인 필요' if not self.role else '관리자만'})")
            return
        g = self.node.guard
        if cmd == "action" and kw.get("name") != "stop" and g.is_fault():
            self.log("WARN", "로봇이 안전 정지 상태입니다. 먼저 [안전 정지 해제]를 하세요")
            if getattr(self, "cur_alarm", None):
                self.popup_alarm(self.cur_alarm)
            return
        # 12-23 chan (리뷰 6): 예전엔 시작·재개·알람 선택이 사전 정지를 저절로 재무장했음 → 재무장은 [재무장]으로만.
        #   시작·재개는 두산 안전 정지·사전 정지·로봇 상태 응답 없음이면 안 보냄
        if (cmd in ("start", "resume", "run_stage") or (cmd == "action" and kw.get("name") != "stop")) \
                and getattr(self, "cctv_on", False):   # 12-28 chan: CCTV 침입 중 (12-29 버그 06: 알람에서 계속하기도)
            self.log("WARN", f"[CCTV] 작업구역 근처에 아직 사람이 있어 {text} 안 함")
            self.popup("cctv", QMessageBox.Warning, "접근 경고 (CCTV)",
                       f"<b>{P.CCTV_ALARM}</b><br><br>사람이 작업구역 밖으로 나간 뒤 다시 누르세요.")
            return
        if cmd in ("start", "resume", "run_stage") or (cmd == "action" and kw.get("name") != "stop"):
            if g.tripped:
                self.log("WARN", "사전 정지 상태입니다. 원인을 확인한 뒤 [재무장]부터 하세요")
                return
            if cmd != "action" and g.available and g.is_fault():
                self.log("WARN", "로봇이 안전 정지 상태입니다. 먼저 [안전 정지 해제]를 하세요")
                return
            if g.available and g.enabled and not g.connected():
                self.log("WARN", "로봇 상태 응답이 없어 안전 감시가 유효하지 않습니다. 연결을 확인하세요")
                return
        if cmd == "control" and kw.get("command") in ("home", "gripper_open", "gripper_close", "move_joint", "move_line") \
                and not self.check_lock("gripper" if kw.get("command") in ("gripper_open", "gripper_close") else "manual", text):
            return
        if cmd in ("start", "resume"):                   # 12-28 chan (P-1): [시작] 흐름이면 ③ 뒤 ④ 를 이어서 요청
            self.run_full, self.auto_insp_sent = True, False
        elif cmd == "run_stage":
            self.run_full = False
        if cmd == "control" and kw.get("command") in ("home", "gripper_open", "gripper_close", "move_joint", "move_line"):
            self.manual_sent_t = time.time()             # 12-30 chan (2차 점검 07): 작업 노드가 받아 시작하기 전에도 '수동 동작 중'
        self.node.send(cmd, **kw)
        self.log(level, f"[사용자] {text}")

    def manual_busy(self, s):
        """12-30 chan (2차 점검 07): 실물 작업 노드는 manual 을 안 보내고, 대기열·이동 직전에는 관절 속도가 0 일 수 있음.
        → 보낸 지 2초 안이거나, 작업 노드 동작 글자가 '수동: …' 인데 아직 '완료'·'실패'·'안 함' 이 아니면 수동 동작 중."""
        if time.time() - getattr(self, "manual_sent_t", 0.0) < 2.0:
            return True
        a = str((s or {}).get("action") or "")
        return a.startswith("수동:") and not a.endswith(("완료",)) and "실패" not in a and "안 함" not in a

    # ---- 12-23 chan 음성 명령 (사용자 "우하단에 마이크 버튼 만들어서 stt가능하게") ----
    def build_mic(self):
        """오른쪽 아래 마이크 버튼. 말한 명령은 그 버튼을 대신 누름 (꺼진 버튼은 안 누름 → 권한·상태 조건 같음)."""
        from collections import deque as _dq
        self.stt_q = _dq()
        self.stt = STT.Listener(lambda t: self.stt_q.append(("text", t)), lambda m: self.stt_q.append(("error", m)))
        self.lbl_stt = QLabel("대화: 말풍선 버튼을 누르면 대화창이 뜹니다 (예: 시작, 몇 장 남았어?, 보고서 써줘, 시공 계획 짜자)")
        self.lbl_stt.setStyleSheet("color:#5d6d7e;")
        self.btn_mic = QPushButton()
        set_mic_button(self.btn_mic)
        self.btn_mic.setFixedSize(48, 36)
        self.btn_mic.clicked.connect(self.mic_clicked)
        self.statusBar().addPermanentWidget(self.lbl_stt, 1)
        self.statusBar().addPermanentWidget(self.btn_mic)
        # 12-23 chan H-5: 공정 끝·완료·알람을 음성 안내 (tts.py). 키 없으면 꺼진 채로 기록만
        self.tts = TTS.Speaker(on_error=lambda m: self.stt_q.append(("error", m)),
                               on_record=self.db_tts)    # 12-28 chan: 안내도 DB(announcements)에
        self.tts.warm(P.CCTV_TTS)                        # 12-28 chan: CCTV 안내는 미리 만들어 둠
        self.chk_tts = QCheckBox("음성 안내")
        self.chk_tts.setChecked(self.tts.enabled)
        self.chk_tts.setEnabled(self.tts.ready)    # 12-24 chan: edge-tts 로 바꿈 (키 대신 엔진 준비 여부)
        self.chk_tts.setToolTip(f"공정이 끝날 때 결과를 소리로 알림 ({TTS.ENGINE} TTS, 기록 ~/c1_logs/tts)" if self.tts.ready
                                else self.tts.why_off)
        self.chk_tts.toggled.connect(lambda on: setattr(self.tts, "enabled", on))
        self.statusBar().addPermanentWidget(self.chk_tts)
        self.tts_prev = None
        self.gem = G.Gemini(G.api_key())                  # 12-28 chan: Gemini 먼저 (사용자 "STT 부터 반영하자"), 없거나 실패하면 OpenAI → 낱말
        self.plan_kw = PV.PlanKeyword(TTS.api_key(), gemini=self.gem)   # 12-23 chan: 시공 계획 창 음성 → 키워드 (수업 예시 방식)
        self.agent = VA.Agent(TTS.api_key(), gemini=self.gem)           # 12-28 chan: HMI 마이크 → 명령 이해·상태 질문
        self.chat, self.talk, self.talk_id = None, None, 0    # 12-28 chan: 대화창
        self.stt_timer = QTimer(self)
        self.stt_timer.timeout.connect(self.stt_poll)
        self.stt_timer.start(100)

    def mic_clicked(self):
        if self.stt.rec:
            self.stt.toggle()
            self.lbl_stt.setText("글자로 바꾸는 중...")
            if self.chat is not None:
                self.chat.status("글자로 바꾸는 중...")
            return
        # 12-28 chan (사용자 "대화상자 누르면 팝업으로 대화창 띄워", "b로 해"): 대화창이 없으면 띄우고 HMI 가 먼저 말한 뒤 듣기.
        #   창이 떠 있으면 누를 때마다 한 번 듣기 (말이 끝나고 조용하면 저절로 멈춤, 다시 눌러도 멈춤)
        if self.chat is None:
            self.talk_open()
        elif not self.stt.busy:
            self.talk_listen(self.talk_id)

    def stt_poll(self):
        rec = self.stt.rec
        busy = self.stt.busy and not rec
        if getattr(self, "_mic_look", None) != (rec, busy):          # 바뀔 때만 다시 그림
            self._mic_look = (rec, busy)
            set_mic_button(self.btn_mic, rec, busy)
            if self.plan_dlg is not None:
                self.plan_dlg.set_mic_state(rec, busy)
            if self.chat is not None:
                self.chat.set_mic_state(rec, busy)
        while self.stt_q:
            kind, val = self.stt_q.popleft()
            if kind == "text":
                self.last_input = time.time()             # 12-29 chan: 음성 명령도 입력으로 침 (자동 로그아웃)
            if kind == "plan":                          # 12-23 chan: 키워드 뽑기 끝 (뒤 스레드) → 창에 반영
                text, kw, how, tok, dlg = val
                if self.plan_dlg is None or dlg is not self.plan_dlg or tok != self.stt_token or self.role != "admin":
                    self.log("INFO", f"[음성 계획] '{text}' → 창이 바뀌어 적용 안 함")    # 12-23 chan (리뷰 17)
                    continue
                res = self.plan_dlg.voice_plan(kw) if kw else "알아들은 키워드 없음"
                self.lbl_stt.setText(f"'{text}' → {res}")
                self.log("INFO", f"[음성 계획] '{text}' → {kw} ({how}) → {res}")
            elif kind == "agent":                       # 12-28 chan: 명령·질문 고르기 끝 (뒤 스레드)
                text, it, how, tok = val
                if tok != self.stt_token or not self.voice_ctx_ok() or (self.plan_dlg is not None and self.plan_dlg.isVisible()):
                    self.log("INFO", f"[음성] '{text}' → 화면·사용자가 바뀌어 실행 안 함")
                    continue
                self.voice_run(text, it, how)
            elif kind == "listen":                      # 12-28 chan: 첫 인사를 다 말함 → 듣기
                self.talk_listen(val)
            elif kind == "talk":                        # 12-28 chan: 대화 한 번 알아듣기 끝 (뒤 스레드)
                self.talk_reply(*val)
            elif kind == "error":
                self.lbl_stt.setText(val.splitlines()[0])
                self.log("WARN", f"[음성] {val}")
                if self.chat is not None:
                    self.chat.status(val.splitlines()[0])
            else:
                self.log("INFO", f"[음성 인식] {self.stt.last_engine or '-'}: '{val}'")   # 12-28 chan: 어느 엔진이 받아썼는지
                if self.chat is not None:
                    self.talk_heard(val)
                    continue
                if not (val or "").strip():
                    self.lbl_stt.setText("알아들은 말이 없습니다. 대화 버튼을 누르고 다시 말해 주세요")
                    continue
                self.handle_voice(val)

    # ---------------------------------------------------------------- 대화창 (12-28 chan, dialog.py · chat_window.py)
    def talk_open(self):
        from paving_hmi.chat_window import ChatWindow
        plan = self.plan_dlg is not None and self.plan_dlg.isVisible()
        self.talk_id += 1
        self.talk = DL.PlanTalk(self.gem) if plan else DL.MainTalk(self.gem, self.agent)
        self.chat = ChatWindow(self.plan_dlg if plan else self, "대화 · 시공 계획" if plan else "대화",
                               self.mic_clicked, self.talk_closed)
        self.chat.show()
        self.log("INFO", "[대화] 시작" + (" (시공 계획)" if plan else ""))
        first = self.talk.OPEN
        if plan:
            v = self.plan_dlg.values()
            first += " " + self.talk.question(self.talk.slot(v), v)
        self.talk_say(first, listen=True)

    def talk_closed(self):
        if self.stt.rec:
            self.stt.toggle()
        self.chat, self.talk = None, None
        self.talk_id += 1                           # 늦게 온 결과는 버림
        self.log("INFO", "[대화] 끝")

    def talk_end(self):
        if self.chat is not None:
            self.chat.close()

    def talk_say(self, text, listen=False):
        """HMI 가 말함: 대화창 + 상태줄 + TTS. listen 이면 다 말한 뒤 한 번 듣기 (첫 인사만, 그 뒤는 작업자가 버튼)."""
        if self.chat is None:
            return
        self.chat.add("HMI", text)
        self.talk.heard("HMI", text)
        self.lbl_stt.setText(text)
        tid = self.talk_id
        self.chat.status("말하는 중..." if listen else "말풍선을 누르고 말씀하세요")
        self.tts.say(text, then=(lambda: self.stt_q.append(("listen", tid))) if listen else None)

    def talk_listen(self, tid):
        if self.chat is None or tid != self.talk_id or self.stt.rec or self.stt.busy:
            return
        if self.stt.toggle(auto=True):
            self.stt_ctx = (self.node.user, self.role, self.plan_dlg, self.stt_token)
            self.chat.status("듣는 중... 말씀이 끝나면 저절로 멈춥니다 (말풍선을 다시 눌러도 멈춤)")
            self.lbl_stt.setText("듣는 중...")

    def talk_heard(self, text):
        text = (text or "").strip()
        self.log("INFO", f"[음성 인식] {self.stt.last_engine or '-'}: '{text}'")
        if not text:
            self.chat.status("알아들은 말이 없어요. 말풍선을 누르고 다시 말씀하세요")
            return
        self.chat.add("me", text)
        if self.voice_stop_first(text):                # 12-29 chan (버그 09): 대화창에서도 멈추는 말은 모델을 안 기다림
            self.chat.add("note", "멈춤 명령을 바로 보냈습니다")
            return
        self.talk.heard("작업자", text)
        self.chat.status("알아듣는 중...")
        tid, talk = self.talk_id, self.talk
        if isinstance(talk, DL.PlanTalk):
            if self.plan_dlg is None:
                self.talk_say("시공 계획 창이 닫혀 있어요.")
                return
            v = self.plan_dlg.values()
            slot = talk.slot(v)
            job = lambda: ("plan", text, slot, *talk.parse(text, slot, v))      # noqa: E731
        else:
            hint = self.voice_hint()
            job = lambda: ("main", text, *talk.turn(text, hint))                # noqa: E731

        def run():
            try:
                out = job()
            except Exception as e:                   # noqa: BLE001
                out = ("error", text, repr(e)[:160])
            self.stt_q.append(("talk", (tid, out)))
        threading.Thread(target=run, daemon=True).start()

    def talk_reply(self, tid, out):
        if tid != self.talk_id or self.chat is None:
            return
        kind, text = out[0], out[1]
        if kind == "error":
            self.log("WARN", f"[대화] 알아듣기 실패: {out[2]}")
            self.talk_say("잘 못 알아들었어요. 다시 말씀해 주세요.")
            return
        if kind == "plan":
            _, _, slot, r, how = out
            dlg = self.plan_dlg
            if dlg is None:
                self.talk_end()
                return
            self.log("INFO", f"[대화 계획] '{text}' → {r} ({how})")
            if r["cancel"]:
                self.talk_say("계획 짜기를 그만둘게요. 창은 그대로 둡니다.")
                self.talk_end()
                return
            kw = dict(r["kw"])
            said = dlg.voice_plan(kw) if kw else ""
            self.talk.mark(kw, r["keep"], slot)
            if slot == "confirm" and r["yes"] is True and not r.get("no") and not r.get("cancel") and not kw:   # 12-30 (2차 점검 35): 모순이면 다시 물음
                bad = dlg.problem()
                if bad:
                    self.talk_say(f"적용할 수 없어요. {bad[0]}")
                    return
                self.chat.add("note", "계획 적용을 요청했습니다. 작업 노드 답을 기다립니다")
                self.tts.say("계획 적용을 요청했습니다.")
                self.plan_voice_wait = True                # 12-29 chan (버그 10): 결과 안내는 plan_ack_tick 에서 한 번
                self.talk_end()
                dlg.voice_plan({"do": "apply"})
                return
            v = dlg.values()
            nxt = self.talk.slot(v)
            lead = (f"{said}." if said and said != "바꾼 것 없음" else
                    "어떤 걸 바꿀까요?" if slot == "confirm" and r["no"] else
                    "" if r["keep"] else "잘 못 알아들었어요." if nxt == slot else "")
            self.talk_say((lead + " " if lead else "") + self.talk.question(nxt, v))
            return
        _, _, r, how = out
        it = r["intent"]
        self.log("INFO", f"[대화] '{text}' → {it} ({how})")
        if it.get("kind") == "ask":
            self.talk_say(self.voice_answer(it["topic"], it.get("key")))
        elif it.get("kind") == "command":
            if it["key"] == "plan":                   # "시공 계획 짜자" → 계획 창을 열고 계획 대화로 이어감
                self.talk_end()
                self.talk_after_plan = True
                self.voice_run(text, it, how)
                self.talk_after_plan = False
                return
            done = self.voice_run(text, it, how)
            res = self.lbl_stt.text().split("→", 1)[-1].strip()
            # 12-30 chan (2차 점검 38): 취소·막힘이면 LLM 이 미리 쓴 '했습니다' 대신 실제 결과
            self.talk_say((r["say"] or res or "했습니다.") if done else (res or "실행하지 않았습니다."))
        else:
            self.talk_say(r["say"] or "잘 못 알아들었어요. 다시 말씀해 주세요.")
        if r.get("end"):
            self.talk_end()

    def voice_buttons(self):
        return {"estop": self.btn_estop, "stop": self.btn_stop, "pause": self.btn_pause, "resume": self.btn_resume,
                "start": self.btn_start, "reset": self.btn_reset, "plan": self.btn_plan, "stock": self.btn_stock,
                "inspect": self.btn_insp, "home": self.btn_home, "run_flat": self.btn_run_flat,
                "run_place": self.btn_run_place, "gripper_open": self.btn_gopen,
                "gripper_close": self.btn_gclose, "report": self.btn_db}   # 12-28 chan: report = DB 열람 창의 AI 보고서

    def handle_voice(self, text):
        ctx = getattr(self, "stt_ctx", None)
        if ctx and (ctx[0] != self.node.user or ctx[1] != self.role or ctx[2] is not self.plan_dlg or ctx[3] != self.stt_token):
            # 12-23 chan (리뷰 17): 녹음한 뒤 로그인·역할·계획 창이 바뀜 → 실행 안 함
            self.lbl_stt.setText(f"'{text}' → 녹음 뒤 화면·사용자가 바뀌어 실행 안 함")
            self.log("INFO", f"[음성] '{text}' → 녹음 뒤 상태가 바뀌어 버림")
            return
        if self.voice_stop_first(text):                # 12-29 chan (버그 09): 계획 창이 떠 있어도 멈추는 말이 먼저
            return
        if self.plan_dlg is not None and self.plan_dlg.isVisible():
            # 12-23 chan: 시공 계획 창이 떠 있으면 말 전체를 계획 키워드로 (LLM 은 느려서 뒤 스레드)
            self.lbl_stt.setText(f"'{text}' → 계획 키워드 찾는 중...")
            tok, dlg = self.stt_token, self.plan_dlg
            threading.Thread(target=lambda: self.stt_q.append(("plan", (text, *self.plan_kw.extract(text), tok, dlg))),
                             daemon=True).start()
            return
        # 12-28 chan (사용자 "stt 지능화: 명령 이해랑 상태 질문 대답"): 멈추는 말은 LLM 없이 바로 (늦으면 안 됨),
        #   나머지는 LLM 이 명령·질문을 고름 (뒤 스레드, voice_agent). 키가 없으면 낱말 방식
        key, _ = STT.parse(text)
        if key in STT.IMMEDIATE:
            self.voice_run(text, {"kind": "command", "key": key, "area": None, "pct": None}, "낱말")
            return
        if self.agent.ready():
            self.lbl_stt.setText(f"'{text}' → 알아듣는 중...")
            tok, hint = self.stt_token, self.voice_hint()
            threading.Thread(target=lambda: self.stt_q.append(("agent", (text, *self.agent.interpret(text, hint), tok))),
                             daemon=True).start()
            return
        self.voice_run(text, VA.rule_intent(text), "낱말")

    def voice_stop_first(self, text):
        """12-29 chan (버그 09): 비상정지·정지·일시정지 같은 말은 어느 음성 경로든 LLM 없이 바로."""
        key, _ = STT.parse(text)
        if key in STT.IMMEDIATE:
            self.voice_run(text, {"kind": "command", "key": key, "area": None, "pct": None}, "낱말")
            return True
        return False

    def voice_ctx_ok(self):
        ctx = getattr(self, "stt_ctx", None)
        return not ctx or (ctx[0] == self.node.user and ctx[1] == self.role and ctx[3] == self.stt_token)

    def voice_hint(self):
        """LLM 에 주는 짧은 화면 상태 (숫자는 대답에 안 씀: 무엇을 물었는지 고르는 데만)."""
        s = self.node.status if time.time() - self.node.status_time < LINK_TIMEOUT else None
        on = [k for k, b in self.voice_buttons().items() if b.isEnabled()]
        plan = (s or {}).get("plan") or {}
        return (f"상태 {P.STATE_TEXT.get((s or {}).get('state'), '작업 노드 없음')}, 계획 인도 {plan.get('area') or '-'}, "
                f"지금 켜진 명령 {', '.join(on) or '없음'}")

    def voice_run(self, text, it, how):
        """의도 실행: 명령은 버튼과 같은 조건 + 확인 창, 질문은 지금 상태로 만든 대답을 글자·로그·음성으로.
        12-30 chan (2차 점검 38): 실제로 실행(버튼 누름·요청)했으면 True. 취소·막힘·못 알아들음은 False (대화창이 LLM 안내 대신 진짜 결과를 말함)."""
        kind = it.get("kind")
        if kind == "none":
            self.lbl_stt.setText(f"'{text}' → 알아들은 명령 없음")
            self.log("INFO", f"[음성] '{text}' → 명령 없음 ({how})")
            return False
        if kind == "pattern":
            if self.plan_dlg is None:
                self.lbl_stt.setText(f"'{text}' → 패턴은 시공 계획 창에서 말하세요")
                return False
            self.lbl_stt.setText(f"'{text}' → {self.plan_dlg.voice_pattern(it.get('area'), it['id'])}")
            return True
        if kind == "ask":
            ans = self.voice_answer(it["topic"], it.get("key"))
            self.lbl_stt.setText(f"'{text}' → {ans}")
            self.log("INFO", f"[음성 질문] '{text}' → {it['topic']} ({how}) → {ans}")
            self.tts.say(ans)
            return True
        key = it["key"]
        if key == "report":                # 12-28 chan: 로봇을 안 움직이므로 확인 창 없이
            self.lbl_stt.setText(f"'{text}' → {self.voice_report()}")
            self.log("INFO", f"[음성] '{text}' → 시공 보고서 ({how})")
            return True
        label = VA.LABEL[key] + (f" ({P.AREAS[it['area']]})" if it.get("area") in ("upper", "lower") else "") \
            + (f" {it['pct']}%" if key == "speed" else "")
        self.log("INFO", f"[음성] '{text}' → {label} ({how})")
        btn = self.sl_speed if key == "speed" else self.voice_buttons()[key]
        if not btn.isEnabled():
            why = self.voice_why(key)
            self.lbl_stt.setText(f"'{text}' → {label}: 지금은 할 수 없음 ({why})")
            return False
        if key not in STT.IMMEDIATE:      # 잘못 알아들어 로봇이 움직이지 않게 확인 (멈추는 명령은 바로)
            with self.popups_hidden():
                ans = QMessageBox.question(self, "음성 명령", f"'{text}'\n\n[{label}] 을(를) 실행할까요?",
                                           QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if ans != QMessageBox.Yes:
                self.lbl_stt.setText(f"'{text}' → 취소")
                return False
            self.update_buttons(self.node.status if time.time() - self.node.status_time < LINK_TIMEOUT else None)
            if not btn.isEnabled() or self.closing:    # 12-23 chan (리뷰 17): 확인창을 보는 동안 상태가 바뀜 → 다시 확인
                self.lbl_stt.setText(f"'{text}' → 확인하는 동안 상태가 바뀌어 실행 안 함")
                return False
        self.lbl_stt.setText(f"'{text}' → {label}")
        if key == "speed":
            self.sl_speed.setValue(int(it["pct"]))
            self.send_speed()
        elif key == "inspect" and it.get("area") in ("upper", "lower"):
            return bool(self.request_inspect(area=it["area"]))     # 12-30: 예전엔 인도 이름이 tol 자리로 들어감
        else:
            btn.click()
        return True

    def voice_report(self):
        """12-28 chan (사용자 "stt 말하면 쓸 수 있게"): DB 열람 창을 열고 가장 최근 작업으로 AI 보고서. 끝나면 음성 안내."""
        self.open_db()
        d = self.db_dlg
        if not d.btn_report.isEnabled():
            return "보고서를 이미 쓰는 중입니다"
        if d.cb_run.count() > 1:
            d.cb_run.setCurrentIndex(1)             # 0 = 전체, 1 = 가장 최근 작업
        if not getattr(self, "report_hooked", False):
            d.report_done.connect(lambda path, md, how: self.tts.say(
                "시공 보고서를 저장했습니다" if path else "보고서를 만들지 못했습니다"))
            self.report_hooked = True
        d.make_report()
        msg = f"작업 {d.cb_run.currentData()} 보고서를 쓰고 있습니다" if d.cb_run.currentData() is not None \
            else "보고서를 쓰고 있습니다"
        self.tts.say(msg)
        return msg

    OP_KEYS = ("start", "pause", "resume", "reset")          # 작업자 이상 (update_buttons 와 같음)
    LOCK_OF = {"start": "task", "run_flat": "task", "run_place": "task", "home": "manual", "gripper_open": "manual",
               "gripper_close": "manual", "inspect": "inspect", "stock": "stock"}

    def voice_why(self, key):
        """12-28 chan: 그 명령이 왜 안 되는지 (update_buttons 조건 순서대로 첫 이유)."""
        label = VA.LABEL.get(key, key)
        btn = self.sl_speed if key == "speed" else self.voice_buttons().get(key)
        if btn is not None and btn.isEnabled():
            return f"[{label}] 버튼은 지금 누를 수 있습니다"
        if key not in ("stop", "estop"):
            if not self.role:
                return "로그인이 필요합니다"
            if key not in self.OP_KEYS and self.role != "admin":
                return "관리자 로그인이 필요합니다"
        s = self.node.status if time.time() - self.node.status_time < LINK_TIMEOUT else None
        if s is None:
            return "작업 노드 연결이 없습니다"
        if s.get("config_error"):
            return "설정 파일 오류가 있습니다"
        st, plan = s.get("state"), s.get("plan") or {}
        if key == "run_flat" and not P.CAPS["run_flat"]:
            return "② 평탄화는 아직 연결되지 않았습니다"
        if key == "start":
            if not plan:
                return "시공 계획을 먼저 적용하세요"
            if st not in (P.READY, P.STOPPED):
                return f"지금 상태가 {P.STATE_TEXT.get(st, st)}입니다"
            if not s.get("calib"):
                return "보정 값이 없습니다"
            steps = plan.get("steps") or [True] * 4
            if steps[1] and not P.CAPS["flat_in_start"]:
                return "계획에 평탄화가 켜져 있는데 아직 [시작]에 연결되지 않았습니다"
        if key == "pause" and st != P.RUNNING:
            return "운전 중이 아닙니다"
        if key == "resume" and st not in (P.PAUSED, P.STOPPED):
            return "일시정지 상태가 아닙니다"
        if key == "reset" and st != P.ESTOP:
            return "비상정지 상태가 아닙니다"
        if key == "inspect" and not self.inspect_alive():
            return "단차 검사 노드 소식이 없습니다"
        if key in self.LOCK_OF:
            if st not in P.MANUAL_STATES:
                return f"작업 노드가 일하는 중입니다 ({P.STATE_TEXT.get(st, st)})"
            ok, why = self.interlock(self.LOCK_OF[key])
            if not ok:
                return why
        return "지금 조건이 맞지 않습니다. 화면 안내를 보세요"

    def voice_answer(self, topic, key=None):
        """12-28 chan: 질문 대답. 숫자는 모두 지금 HMI 가 가진 값 (LLM 이 만들지 않음)."""
        if topic == "why":
            return self.voice_why(key)
        if topic == "eta":
            t = self.lbl_eta.text().replace("남은 시간:", "").strip()
            return f"남은 시간은 {t}입니다" if t and t != "-" else "지금은 남은 시간을 계산할 수 없습니다"
        if topic == "problems":
            pc = self.problem_cells()
            parts = [f"{k} {len(v)}칸, " + ", ".join(f"{n}번" for n, _ in v[:6]) + (" 등" if len(v) > 6 else "")
                     for k, v in pc.items() if v]
            return ". ".join(parts) if parts else "문제 칸이 없습니다"
        s = self.node.status if time.time() - self.node.status_time < LINK_TIMEOUT else None
        if s is None:
            return "작업 노드 연결이 없습니다"
        st = P.STATE_TEXT.get(s.get("state"), s.get("state"))
        if topic == "progress":
            cells = (s.get("place") or {}).get("cells") or []
            done = sum(1 for c in cells if c == P.CELL_DONE)
            bad = sum(1 for c in cells if c in (P.CELL_FAIL, P.CELL_SKIP))
            i = s.get("stage", -1)
            now = f" 지금 {P.STAGES[i]} 공정입니다" if isinstance(i, int) and 0 <= i < 4 and s.get("state") == P.RUNNING else ""
            return (f"블록 {done}장 놓았고 {len(cells) - done - bad}장 남았습니다"
                    + (f", 실패·건너뜀 {bad}장" if bad else "") + f". 상태는 {st}입니다.{now}")
        if topic == "stock":
            counts = (s.get("stock") or {}).get("counts") or []
            if not any(c is not None for c in counts):
                return "적재대를 아직 재지 않았습니다"
            parts = [f"{k + 1}번 {c}장" if c is not None else f"{k + 1}번 안 잼" for k, c in enumerate(counts)]
            return f"적재대 {', '.join(parts)}, 모두 {sum(c for c in counts if c is not None)}장입니다"
        act = s.get("action") or ""
        return f"상태는 {st}입니다" + (f". {act}" if act else "")

    def plan_values(self):
        return dict(self.plan_draft)

    def update_need(self, *_):
        """12-23 chan: 계획 요약 (인도별 패턴·블록 수, 평탄화)."""
        from paving_hmi import pattern as PT
        kw = self.plan_draft
        rows = []
        for a in P.plan_areas(kw):
            p = (kw.get("patterns") or {}).get(a) or {"id": kw.get("pattern")}
            code = PT.code_of(p.get("id"), p.get("code", ""))
            n, nh, nv = PT.count(code)
            rows.append(f"{P.AREAS[a]} <b>{P.PATTERNS.get(p.get('id'), p.get('id'))}</b> {n}장")
        flat = f"최대 {kw.get('passes')}회 + 다지기"          # 12-29 chan: 모드 없음, 횟수 한도만
        self.lbl_plan.setText("<br>".join(rows) + f"<br>평탄화 {flat}<br>단차 ±{kw.get('tol', 1.0):.1f} mm")
        self.lbl_plan.setMinimumHeight(self.lbl_plan.sizeHint().height())

    FLAT_SIG = ("tool", "mode", "phase", "step", "pass_done", "progress", "before_sd", "after_sd")

    def reset_flat_view(self):
        """12-15 사용자 "정지하고 계획 적용하면 다 초기화": HMI 가 모아 둔 평탄화 그림(잰 점·쓸기·깎임)을 비움.
        작업 노드 flat 상태는 마지막 값이 남아 있으므로, 그 값이 바뀔 때(새 평탄화 시작)까지 빈 그림."""
        nd = self.node
        self.probe_rec = ProbeRecorder()
        nd.flat_surf, nd.flat_plan = [], None
        if hasattr(self, "flat_v2"):
            self.flat_v2.reset()
            if hasattr(self, "flat_live"):
                self.flat_live.reset()
            if hasattr(self, "tamp_track"):
                self.tamp_track.reset()                       # 12-29 chan: v2 지도·추이도 비움 (다음 요청이 오면 새로)
        f = (nd.status or {}).get("flat") or {}
        self.flat_hold = tuple(f.get(k) for k in self.FLAT_SIG)

    def apply_plan(self):
        """[시공 계획 짜기 · 적용]. 12-23 chan: 시공 계획 창(PlanEditor)에서 패턴·공정을 정하고 [이 계획 적용]. 취소하면 False."""
        s = self.node.status or {}
        warn = ("정지·완료 상태라 적용하면 처음부터 다시 합니다 (지금까지의 진행 기록·이어서 하기 파일이 지워짐)"
                if s.get("state") in (P.STOPPED, P.DONE) else "")
        dlg = PlanEditor(self, getattr(self, "plan_edit", None) or self.plan_draft, warn, mic=self.mic_clicked)
        self.plan_dlg = dlg
        self.stt_token += 1                       # 12-23 chan (리뷰 17): 창을 열기 전 시작한 음성 결과는 이 창에 안 씀
        if getattr(self, "talk_after_plan", False):    # 12-28 chan: 대화로 연 계획 창은 계획 대화를 바로 시작
            QTimer.singleShot(400, lambda: self.chat is None and self.plan_dlg is dlg and self.talk_open())
        with self.popups_hidden():
            ok = dlg.exec_() == QDialog.Accepted
        self.stt_token += 1
        self.plan_dlg = None
        if isinstance(self.talk, DL.PlanTalk):       # 12-28 chan: 계획 창이 닫히면 계획 대화도 끝
            self.talk_end()
        if not ok:
            self.log("INFO", "[사용자] 시공 계획 창 취소 (계획 안 보냄)")
            return False
        kw = dlg.values()
        kw["flat_force"] = FLAT_FORCE_FIXED
        self.plan_draft = dict(kw)
        self.update_need()
        self.reset_flat_view()
        if not self.send_plan(kw, None):
            return False
        pats = ", ".join(f"{P.AREAS[a]} {P.PATTERNS[p['id']]}" for a, p in kw["patterns"].items())
        self.log("INFO", f"[사용자] 계획 적용 요청: {P.AREAS[kw['area']]} ({pats}), "
                 + f"평탄화 최대 {kw['passes']}회"
                 + " + 다지기"                 # 12-16 사용자 "다지기 그냥 평탄화에 무조건 포함", 12-23 "탬핑은 기존 그대로"
                 + f", 단차 ±{kw['tol']:.1f}mm")
        return True

    PLAN_TIMEOUT = 5.0

    def send_plan(self, kw, then):
        """12-23 chan (리뷰 2·3·16): 계획에 요청 번호를 붙여 보내고, 작업 노드가 같은 번호로 받아들였다고 답한 뒤에만
        then("start" 처음부터 시작 / "fresh" 초기화 확인 뒤 시작)을 실행. 거절·시간 초과·정지·로그아웃·끊김이면 버림."""
        if not self.allowed("plan"):
            self.require("시공 계획 적용")
            return False
        self.plan_req += 1
        req = f"{getattr(self, 'plan_sess', 'hmi')}-{self.plan_req}"
        pr = (self.node.status or {}).get("plan_result")
        self.plan_wait = {"req": req, "t": time.time(), "then": then,
                          "sent_pr": json.dumps(pr, sort_keys=True) if pr else None}
        self.cmd("plan", "INFO", f"계획 보냄 (요청 {req})", req=req, **kw)
        return True

    def plan_ack_tick(self, s):
        """refresh 마다: 계획 답 확인. 옛 작업 노드(req 를 안 돌려줌)는 보낸 뒤 바뀐 plan_result 를 답으로 봄."""
        w = self.plan_wait
        if not w:
            return
        pr = (s or {}).get("plan_result")
        mine = bool(pr) and (pr.get("req") == w["req"]
                             or ("req" not in pr and json.dumps(pr, sort_keys=True) != w["sent_pr"]))
        if not mine:
            if time.time() - w["t"] > self.PLAN_TIMEOUT:
                self.plan_wait = None
                self.plan_not_applied(s, "답 없음")
                self.log("ERROR", "계획 적용 답이 없습니다 (작업 노드 확인). 시작하지 않음")
                self.popup("plan", QMessageBox.Warning, "계획 적용 실패", "<b>작업 노드가 계획에 답하지 않았습니다</b><br>"
                           "화면의 계획은 아직 적용되지 않은 초안입니다. 작업 노드를 확인한 뒤 다시 [계획 적용]을 누르세요.")
            return
        self.plan_wait = None
        if not pr.get("accepted"):
            self.plan_not_applied(s, "거절")
            return                                   # 거절 팝업은 refresh 의 plan_result 처리에서
        self.plan_edit = None
        if getattr(self, "plan_voice_wait", False):
            self.plan_voice_wait = False
            self.tts.say("계획을 적용했습니다.")
        self.reset_inspect_data()                    # 12-23 chan (리뷰 12): 승인된 새 계획 → 검사 결과·이력 새로
        then = w.get("then")
        if then == "start":
            self.cmd("start", "INFO", "자동 시공 시작")
        elif then == "fresh":
            self._start_if_reset(pr.get("msg") or "")

    def plan_not_applied(self, s, why):
        """12-29 chan (버그 10·13): 거절·답 없음 → 화면 요약은 지금 적용된 계획, 보낸 계획은 다음에 창을 열 때 초안으로."""
        self.plan_edit = dict(self.plan_draft)
        approved = (s or {}).get("plan")
        if approved:
            self.fill_plan_form(approved)
            self.log("WARN", f"계획 {why}: 화면은 지금 적용된 계획으로 되돌림 (보낸 계획은 [계획 짜기] 창에 초안으로 남음)")
        if getattr(self, "plan_voice_wait", False):
            self.plan_voice_wait = False
            self.tts.say("계획이 적용되지 않았습니다. 화면을 확인해 주세요.")

    def reset_inspect_data(self):
        m = self.node.insp_meas or {}
        self.insp_local = None
        self.depth.clear()                                      # 12-28 chan: 깊이 높이 지도도 새로
        self.insp_ignore = (m.get("seq"), m.get("area"))       # 지금 남아 있는(retained) 결과는 새 계획에 안 섞음

    def start_clicked(self):
        """[시작]. 12-14: 설치 구역 콤보만 바꾸고 [계획 적용]을 안 누르면 작업 노드는 예전 구역으로 했음
        (아래쪽 인도를 골랐는데 위쪽 인도를 평탄화). 콤보가 작업 노드 계획과 다르면 계획을 먼저 보낸다
        (같은 토픽이라 작업 노드는 계획 → 시작 순서로 받음)."""
        s = self.node.status or {}
        plan = s.get("plan") or {}
        if not self.check_lock("task", "시작"):
            return
        steps = plan.get("steps") or [True] * 4
        if plan and ((steps[1] and not P.CAPS["flat_in_start"]) or (steps[3] and not P.CAPS["inspect_in_start"])):
            self.log("WARN", "계획에 평탄화가 켜져 있으면 [시작]은 아직 안 됩니다 (평탄화 미통합). "
                             "계획에서 평탄화를 끄거나 [③ 블록 설치]를 누르세요")      # 12-28 chan: ④ 는 이제 됨 (CAPS inspect_in_start)
            return
        # 12-23 chan (사용자 "모든 공정에서 중단 발생하면 재개할 수 있게 하고 초기화 할건지도 물어보게"):
        #   정지(또는 작업 노드를 다시 켜서 기록을 불러온) 상태에서 [시작] → 이어서 할지 처음부터 할지 묻는다
        r = s.get("resume") or {}
        if s.get("state") == P.STOPPED and plan and isinstance(r.get("stage"), int) and 0 <= r["stage"] < len(P.STAGES):
            where = f"{r['stage'] + 1}. {P.STAGES[r['stage']]}" + (f" {r['cell']}번 칸" if r.get("cell") else "")
            done = (s.get("place") or {}).get("cells") or []
            self.popup("resume", QMessageBox.Question, "중단된 작업",
                       f"<b>중단된 작업이 있습니다</b><br>이어서 할 곳: <b>{where}</b>부터"
                       f"<br>놓은 블록: {sum(1 for c in done if c == P.CELL_DONE)} / {len(done)}개<br><br>"
                       "[이어서 하기] = 끝낸 공정·칸은 건너뜀<br>"
                       "[처음부터 (초기화)] = 진행 기록을 지우고 같은 계획으로 ① 적재대 확인부터",
                       [("이어서 하기", lambda: self.cmd("start", "INFO", f"이어서 하기 ({where}부터)")),
                        ("처음부터 (초기화)", self.restart_fresh), ("취소", None)])
            return
        if not plan:                                # 12-23 chan: 계획이 없으면 시공 계획 창부터
            if self.apply_plan() and self.plan_wait:  # 12-23 chan (리뷰 3): 작업 노드가 받아들인 뒤에만 시작
                self.plan_wait["then"] = "start"
                self.log("INFO", "계획 적용 답을 받으면 시작합니다")
            return
        self.cmd("start", "INFO", "자동 시공 시작")

    def resume_clicked(self):
        """[재개]. 12-23 chan (사용자 "시작 버튼만 불 들어오는거 그냥 재개도 불 들어오게"): 일시정지면 재개,
        정지(이어서 할 곳이 있음)면 묻지 않고 바로 이어서 하기 ([시작]은 이어서/처음부터를 물음)."""
        s = self.node.status or {}
        if s.get("state") == P.STOPPED:
            r = s.get("resume") or {}
            where = (f"{r['stage'] + 1}. {P.STAGES[r['stage']]}" + (f" {r['cell']}번 칸" if r.get("cell") else "")
                     if isinstance(r.get("stage"), int) and 0 <= r["stage"] < len(P.STAGES) else "멈춘 곳")
            self.close_popup("resume")
            self.cmd("start", "INFO", f"이어서 하기 ({where}부터)")
        else:
            self.cmd("resume", "INFO", "재개")

    def restart_fresh(self):
        """중단 팝업 [처음부터 (초기화)]: 작업 노드의 지금 계획을 다시 보내 초기화(진행 기록 파일도 지움) 후 시작."""
        plan = dict((self.node.status or {}).get("plan") or {})
        if not plan:
            return
        if not self.require("처음부터 다시 (계획 다시 적용)"):     # 12-23 chan (리뷰 2): 작업자는 계획 권한이 없음
            return
        if not self.check_lock("task", "처음부터 다시"):
            return
        self.reset_flat_view()
        self.log("WARN", "[사용자] 처음부터 다시 (진행 기록 초기화)")
        # 12-23 chan (리뷰 2): 1.5 s 단발 타이머 대신, 같은 요청 번호의 승인 답을 받은 뒤 시작 (정지·로그아웃 등이면 버림)
        self.send_plan(plan, "fresh")

    def _start_if_reset(self, msg=""):
        """초기화가 받아들여졌을 때만 시작 (블록을 들고 있거나 밀기 중이면 작업 노드가 초기화를 거부함).
        12-24 chan (실기 "밀기 중이나 블록 집은 상태라 할 수 없다고 뜸"): 전엔 계획 답 직후의 상태(stage_st·resume)로 판단 →
        작업 스레드가 아직 [시작]을 기다리는 자리에 안 들어와 화면 초기화(_reset_view)가 [시작] 뒤로 미뤄진 경우에도
        "초기화 안 됨" 으로 막았음. 작업 노드는 [시작]을 받을 때 _take_reset 으로 초기화하므로,
        거부 여부는 작업 노드 답 문구("초기화 안 함: 이유")로만 판단."""
        if not self.check_lock("task", "처음부터 시작"):
            return
        if "초기화 안 함" in msg:
            why = msg.split("초기화 안 함", 1)[1].strip(" :()")
            self.log("WARN", f"초기화가 안 됨 ({why}). [시작] = 이어서")
            self.popup("resume", QMessageBox.Warning, "초기화 안 됨",
                       f"처음부터 할 수 없습니다: {why}<br>이어서 하거나, 정리한 뒤 다시 시도하세요.",
                       [("이어서 하기", self.resume_clicked), ("닫기", None)])
            return
        self.cmd("start", "INFO", "자동 시공 시작 (처음부터)")

    def send_speed(self):
        v = self.sl_speed.value()
        self.cmd("control", "INFO", f"속도 {v}%", command="set_speed", value=float(v))

    def db_pub(self, kind, **kw):
        """12-28 chan: DB 기록 노드로 따로 저장할 것 (kind=tts·eta). /paving/hmi_log 에 kind 를 붙여 보냄."""
        try:
            self.node.log_pub.publish(String(data=json.dumps(dict(kind=kind, user=self.node.user, **kw),
                                                             ensure_ascii=False, default=str)))
        except Exception:                        # noqa: BLE001  rclpy 가 꺼지는 중일 때
            pass

    def db_tts(self, text, played, why):
        self.db_pub("tts", level="INFO", text=text, played=bool(played), why=why)

    def log(self, level, text):
        row = (level, time.strftime("%H:%M:%S"), text)
        self.logs.append(row)
        self.node.log_pub.publish(String(data=json.dumps({"level": level, "text": text, "user": self.node.user},
                                                         ensure_ascii=False)))    # DB 에도 남김 (2026-12-14)
        if not hasattr(self, "cb_level"):
            return
        allowed = [("INFO", "WARN", "ERROR"), ("WARN", "ERROR"), ("ERROR",)][self.cb_level.currentIndex()]
        if level in allowed:          # 12-23 chan (리뷰 20): 매번 전체를 다시 쓰지 않고 한 줄만 붙임
            self.txt_log.append(self._log_html(row))
            self.txt_log.verticalScrollBar().setValue(self.txt_log.verticalScrollBar().maximum())

    @staticmethod
    def _log_html(row):
        l, t, m = row
        color = {"INFO": "#17202a", "WARN": "#b9770e", "ERROR": "#c0392b"}.get(l, "#17202a")
        return f'<span style="color:{color}">{t} [{l}] {html.escape(m)}</span>'

    def redraw_log(self):
        allowed = [("INFO", "WARN", "ERROR"), ("WARN", "ERROR"), ("ERROR",)][self.cb_level.currentIndex()]
        rows = [r for r in list(self.logs)[-300:] if r[0] in allowed]
        self.txt_log.setHtml("<br>".join(self._log_html(r) for r in rows))
        self.txt_log.verticalScrollBar().setValue(self.txt_log.verticalScrollBar().maximum())

    def fill_plan_form(self, plan):
        """작업 노드가 이미 가진 계획으로 계획 요약을 채움 (HMI 를 켠 뒤 처음 한 번, 12-15).
        12-23 chan: 콤보 대신 plan_draft (시공 계획 창이 이 값으로 열림)."""
        self.plan_draft.update({k: v for k, v in plan.items() if v is not None})
        self.update_need()
        self.apply_role()
    def changed(self, key, value):
        if self.last.get(key) != value:
            self.last[key] = value
            return True
        return False

    # ---------------------------------------------------------------- 갱신
    def safe(self, name, fn, *a):
        """12-29 사용자 "다지기 1/10 에서 안 늘어남, 알람·팝업 안 뜸": 화면 갱신 한 부분이 예외를 내면 그 뒤 (로봇 상태·알람)가
        200 ms 마다 통째로 건너뛰어져 마지막 글자에 멈춰 보임 → 부분마다 따로 잡아 나머지는 계속 갱신, 오류는 10 s 에 한 번 남김."""
        try:
            return fn(*a)
        except Exception as e:                   # noqa: BLE001 (화면 갱신은 멈추면 안 됨)
            now, bad = time.time(), self.__dict__.setdefault("_safe_t", {})
            if now - bad.get(name, 0.0) > 10.0:
                bad[name] = now
                import traceback
                traceback.print_exc()
                try:
                    self.log("ERROR", f"화면 갱신 오류 ({name}): {type(e).__name__}: {e}")
                except Exception:                # noqa: BLE001
                    pass
            return None

    def refresh(self):
        for name, fn in (("검사 대기열", self.inspect_queue_tick), ("④ 자동", self.auto_inspect_tick),
                         ("불량", self.defect_tick), ("CCTV", self.cctv_tick)):         # 12-28 chan (P-1)
            self.safe(name, fn)
        now = time.time()
        task_ok = now - self.node.status_time < LINK_TIMEOUT
        robot_ok = now - self.node.joint_time < LINK_TIMEOUT
        self.led_task.set(task_ok)
        self.led_robot.set(robot_ok)
        jd = self.node.joint_deg
        self.lbl_joint.setText("\n".join("  ".join(f"J{i + 1} {jd[i]:6.1f}" for i in range(k, k + 3)) for k in (0, 3))
                               if jd and robot_ok else "수신 없음")

        s = self.node.status if task_ok else None
        # 12-15 실측 힘 3~4 N 이 계속 뜸: 기준값을 단계 시작 때만 잡아 그 뒤 쥔 스크래퍼·블록 무게가 힘으로 보였음
        #   → 쥔 것이 바뀔 때(스크래퍼 집음·반납, 그리퍼 닫힘·열림) 기준값 다시
        if s:
            held = (str((s.get("flat") or {}).get("tool")), bool(s.get("gripper_closed")))
            if self.changed("held_obj", held) and self.last.get("held_init"):
                self.force_rezero(f"쥔 것 바뀜: 스크래퍼 {held[0]}, 그리퍼 {'닫힘' if held[1] else '열림'}")
            self.last["held_init"] = True
        # 12-23 chan (리뷰 16): 처음 한 번만이 아니라 작업 노드에 적용된 계획이 바뀔 때마다 계획 요약을 맞춤
        #   (다른 HMI 에서 바꾼 경우 포함). 계획 창이 떠 있거나 답을 기다리는 중이면 초안을 건드리지 않음
        if s and s.get("plan") and self.changed("approved_plan", json.dumps(s["plan"], sort_keys=True)) \
                and self.plan_dlg is None and not self.plan_wait:
            self.safe("계획 요약", self.fill_plan_form, s["plan"])
        # 12-29 jhk: 알람보다 먼저 도는 화면도 따로 잡음 (여기서 멈추면 알람·팝업까지 못 갔음)
        self.safe("계획 답", self.plan_ack_tick, s)
        self.safe("버튼", self.update_buttons, s)
        self.safe("① 적재대", self.update_stock, s)      # 재고 측정 노드 결과는 작업 노드 없이도 보여 줌
        self.safe("부분 보수", self.repair_poll)          # 12-28 chan: 07 부분 보수 상태 (④ 그림보다 먼저)
        self.safe("④ 단차", self.update_inspect, s)      # 단차 검사 노드 결과도 작업 노드 없이 보여 줌
        if not s:
            self.update_alarm(None, self.inspect_ask_alarm())
            self.lbl_state.setText("작업 노드 연결 없음")
            self.lbl_state.setStyleSheet("color: white; background: #7f8c8d; border-radius: 8px; padding: 6px;")
            if self.changed("link", False) and "state" in self.last:
                self.log("ERROR", "작업 노드와 연결이 끊겼습니다")
                self.stop_all("작업 노드 연결 끊김")         # 12-23 chan (리뷰 5): 예약 시작·검사 대기열 버림
                # 12-23 chan (리뷰 14): 예전엔 여기서 'alarm' 팝업을 닫아 방금 띄운 검사 알람까지 닫혔음 → 작업 알람만 정리됨(update_alarm)
                self.popup("link", QMessageBox.Warning, "통신 끊김",
                           "작업 노드와 연결이 끊겼습니다.\n작업 노드가 켜져 있는지, 같은 네트워크 설정인지 확인하세요."
                           "\n(다시 연결되면 이 창은 저절로 닫힘)",
                           [("로그 보기", lambda: self.cb_level.setCurrentIndex(1)), ("닫기", None)])
            return
        if self.changed("link", True):
            self.close_popup("link")

        state = s["state"]
        self.safe("기다림", self.update_wait, s)          # 12-23 chan (H-2)
        st3 = (s.get("stage_st") or [0] * 4)[3] == P.S_DONE
        if self.changed("stage4_done", st3) and st3 and self.last.get("stage4_init"):
            self.safe("재검사", self.offer_reinspect)     # 12-23 chan (P-2): 작업 흐름의 ④ 가 끝남 → 다음 조치
        self.last["stage4_init"] = True
        self.lbl_state.setText(P.STATE_TEXT.get(state, state))
        fg = "#17202a" if state == P.IDLE else "white"
        self.lbl_state.setStyleSheet(f"color: {fg}; background: {STATE_COLOR.get(state, '#7f8c8d')};"
                                     " border-radius: 8px; padding: 6px;")
        ce = s.get("config_error")
        if self.changed("config_error", ce) and ce:
            self.log("ERROR", f"[E13 CONFIG_INVALID] {ce}")
            self.popup("config", QMessageBox.Critical, "설정 파일 오류 (E13)",
                       f"<b>작업 노드 설정 파일 오류</b><br>{ce}<br><br>"
                       "계획 적용·기준 측정·시작을 받지 않습니다.<br>파일을 고친 뒤 작업 노드를 다시 실행하세요.",
                       [("닫기 (고친 뒤 저절로 사라짐)", None)])
        elif not ce:
            self.close_popup("config")
        pr = s.get("plan_result")
        # 12-23 chan (리뷰 16): 같은 내용의 거절이 반복돼도 요청 번호가 다르면 다시 알림 (req 포함 비교)
        if pr and self.changed("plan_result", json.dumps(pr, sort_keys=True)):
            if pr["accepted"]:
                self.log("INFO", pr["msg"])
            else:
                self.log("ERROR", pr["msg"])
                self.popup("plan", QMessageBox.Warning, "계획 오류",
                           f"<b>계획을 적용하지 않았습니다</b><br>{pr['msg']}<br><br>값을 고친 뒤 다시 [계획 적용]을 누르세요.",
                           [("시공 계획 다시 짜기", self.apply_plan), ("닫기", None)])
        # 12-14: 작업 노드가 쓰는 설치 구역(launch area:= 또는 계획 적용 결과)을 콤보에 맞춤
        area = (s.get("plan") or {}).get("area")
        if area in P.AREAS and self.changed("plan_area", area):
            self.plan_draft["area"] = area
            self.safe("필요 블록", self.update_need)
        prev_state = self.last.get("state")
        if self.changed("state", state):
            self.log("ERROR" if state == P.ESTOP else "INFO", f"상태: {P.STATE_TEXT.get(state, state)}")
            # 12-14: HMI 를 켰을 때 이미 완료 상태면 팝업 안 띄움 (작업 중 → 완료로 바뀔 때만)
            if state == P.DONE and prev_state is not None and not self.insp_follows(s):   # 12-28 jhk: ④ 를 이어서 재면 그 뒤에 띄움 (update_stages)
                self.safe("시공 완료 창", self.popup_done, s)
        if self.changed("action", s["action"]) and s["action"]:
            self.log("WARN" if s["action"].startswith("[E") else "INFO", s["action"])

        # 12-29: 로봇 상태·알람을 먼저 (그림 쪽 예외가 알람·팝업을 막지 않게), 부분마다 따로 잡음
        self.safe("로봇 상태", self.update_robot, s)
        self.safe("알람", lambda: self.update_alarm(s["alarm"], self.inspect_ask_alarm()))   # 12-23 chan (리뷰 14): 출처별로 따로
        self.safe("알림", self.update_notice, s.get("notice"))
        self.safe("공정 단계", self.update_stages, s)
        self.safe("② 평탄화", self.update_flat, s)
        self.safe("③ 설치", self.update_place, s)

    def update_notice(self, n):
        """12-24 chan (사용자 "팝업만 띄워 주고 자동으로 버리게"): 작업 노드의 알림. 로봇은 멈추지 않으므로 [닫기]만 있는 팝업.
        같은 id 는 한 번만 (처음 켰을 때 지난 알림은 안 띄움)."""
        if not n or not isinstance(n, dict):
            return
        nid = n.get("id")
        if self.notice_seen is None:          # HMI 를 켜고 처음 받은 상태: 지난 알림이므로 기억만
            self.notice_seen = nid
            return
        if nid == self.notice_seen:
            return
        self.notice_seen = nid
        self.log("WARN", f"{n.get('title', '알림')}: {n.get('msg', '')}")
        box = self.popup("notice", QMessageBox.Information, n.get("title", "알림"),
                         f"<b>{html.escape(n.get('title', '알림'))}</b><br>{html.escape(n.get('msg', ''))}"
                         "<br><br>로봇이 자동으로 처리합니다 (멈추지 않음). 이 창은 5초 뒤 저절로 닫힙니다.")
        # 12-24 chan (사용자 "불량 블록 팝업 5초 뒤에 자동으로 닫히게"): 그 사이 새 알림으로 바뀌었으면 새 것은 안 닫음
        if box is not None:
            QTimer.singleShot(NOTICE_CLOSE_MS, lambda b=box: self.popups.get("notice") is b and self.close_popup("notice"))

    def update_stages(self, s):
        # 공정별 진행도 % (2026-12-14, chan): 단계 칸 글자 뒤에 붙임. 계산은 protocol.stage_progress (웹과 같음)
        # 12-23 chan: 평탄화 노드가 보내는 지금 인도(area)를 넣어 양쪽 인도 진행률을 이어서 계산
        fs = self.node.flat_st if time.time() - self.node.flat_st_time < 3.0 else {}
        if fs.get("area") and s.get("flat") is not None and not s["flat"].get("area"):
            s = dict(s, flat=dict(s["flat"], area=fs["area"]))
        pct = P.stage_progress(s, self.node.insp_meas)
        prev, self.tts_prev = self.tts_prev, (list(s["stage_st"]), s["state"])
        if prev is not None:                       # 12-23 chan H-5: 바뀐 순간에만 안내
            if s["state"] != prev[1]:              # 12-28 chan: 정지·일시정지·재개·비상정지도 말함
                t = TTS.state_text(s["state"], prev[1])
                if t:
                    self.tts.say(t)
            for i in range(4):
                if s["stage_st"][i] == P.S_DOING and prev[0][i] != P.S_DOING:     # 12-28 chan: 공정 시작
                    if i == 3 and prev[0][i] == P.S_DONE and getattr(self, "tts_insp_on", False):
                        continue                   # 12-30 사용자 "TTS도": 양쪽 중 다음 인도 시작은 말 안 함 (처음 한 번만)
                    if i == 3:
                        self.tts_insp_on = True
                    self.tts.say(TTS.stage_start_text(i, again=prev[0][i] == P.S_ALARM))
                elif s["stage_st"][i] == P.S_DONE and prev[0][i] in (P.S_DOING, P.S_ALARM):   # 12-28 jhk: 건너뛴 공정(대기 → 완료)은 끝났다고 안 함
                    said = getattr(self, "insp_said", None)
                    if i == 3 and (self.insp_more() or getattr(self, "insp_manual", False)
                                   or (said is not None and said == (self.node.insp_meas or {}).get("seq"))):
                        # 12-30 사용자 "양쪽 할때 한쪽 끝나면 한쪽 팝업 바로 띄우면서 바로 읽더라 다 하고 하게": HMI 가 맡긴 ④ 는
                        #   검사 대기열이 다 끝난 곳(insp_finished)에서 한 번만 말하고 창을 띄움 (작업 상태 완료는 인도마다 옴)
                        continue
                    if i == 3:
                        self.tts_insp_on = False
                    if i == 3 and getattr(self, "tts_all_wait", False):
                        self.tts_all_wait = False      # 12-30: ④ 끝과 모든 공정 끝을 한 번에 (따로 두 번 말하던 것)
                        self.tts.say(TTS.stage_done_text(i, s) + " 모든 공정이 끝났습니다.")
                        self.popup_done(s)
                    else:
                        self.tts.say(TTS.stage_done_text(i, s))
                elif s["stage_st"][i] == P.S_ALARM and prev[0][i] != P.S_ALARM:
                    self.tts.say(f"{P.STAGES[i]} 중 알람입니다. 화면을 확인해 주세요.")
            if s["state"] == P.DONE and prev[1] != P.DONE:
                # 12-28 jhk: ④ 를 이어서 잴 거면 그것까지 끝난 뒤에 말함
                self.tts_all_wait = self.insp_follows(s)
                if not self.tts_all_wait:
                    self.tts.say("모든 공정이 끝났습니다.")
            elif s["state"] == P.RUNNING:
                self.tts_all_wait = False
        for i, l in enumerate(self.stage_lbls[:4]):
            bg, fg = STAGE_STYLE[s["stage_st"][i]]
            l.setStyleSheet(f"background: {bg}; color: {fg}; border-radius: 8px;")
            l.setText(f"{'①②③④'[i]} {P.STAGES[i]}  {pct[i]}%")
        done = s["state"] == P.DONE
        bg, fg = STAGE_STYLE[P.S_DONE if done else P.S_WAIT]
        self.stage_lbls[4].setStyleSheet(f"background: {'#1e8449' if done else bg}; "
                                         f"color: {'white' if done else fg}; border-radius: 8px;")
        if self.changed("stage", s["stage"]) and s["stage"] >= 0:
            self.force_rezero(f"단계 시작: {P.STAGES[s['stage']]}")   # 쥔 물건이 바뀌므로 힘 기준값 다시 잡음
            self.tabs.setCurrentIndex(s["stage"])          # 진행 중인 단계 탭으로 자동 전환
            self.log("INFO", f"단계 시작: {P.STAGES[s['stage']]}")

    def stock_measured_view(self, s):
        """재고 측정 노드 결과가 있으면 그것을 적재대 그림 형식으로 바꿔 준다 (없으면 None)."""
        m = self.node.stock_meas
        if not m or (m.get("seq", 0) == 0 and m.get("state") != "measuring"):
            return None
        if not self.stock_alive():                     # 12-29 chan (버그 20): 재고 노드가 끊기면 지난 값 대신 작업 노드 값
            return None
        need = s["stock"]["need"] if s and s.get("plan") else m.get("need", 0)
        cur = m.get("current", -1)
        if self.changed("stock_seq_state", (m.get("seq"), m.get("state"))):
            if m.get("state") == "measuring":
                self.log("INFO", "재고 측정 중")
            elif m.get("state") == "done":
                txt = " · ".join(f"{i + 1}번 {'실패' if f else f'{c}개'}"
                                 for i, (c, f) in enumerate(zip(m["counts"], m["failed"])))
                bad = any(m["failed"]) or (need and m["total"] < need)
                self.log("WARN" if bad else "INFO", f"재고 측정 결과: {txt} · 합계 {m['total']}개"
                         + (f" / 필요 {need}개" if need else ""))
                for i, r in enumerate(m.get("reasons") or []):
                    if m["failed"][i] and r:
                        self.log("WARN", f"기둥 {i + 1} 측정 실패: {r}")
        if self.changed("stock_cur", (m.get("seq"), cur)) and cur >= 0:
            self.log("INFO", f"기둥 {cur + 1} 측정 중")
        return {"rows": m.get("rows", 2), "cols": m.get("cols", 2), "counts": m["counts"], "heights": m["heights"],
                "failed": m["failed"], "current": cur, "need": need, "max_stack": m.get("max_stack", 3),
                "next": None, "measuring": m.get("state") == "measuring", "source": "재고 측정"}

    def update_stock(self, s):
        st = self.stock_measured_view(s) or (s["stock"] if s else None)
        if st is None:
            self.stock_view.set_data([], -1, 3)
            self.lbl_stock.setText("작업 노드·재고 측정 노드 없음")
            self.lbl_stock.setStyleSheet("color: #7f8c8d;")
            return
        failed = st.get("failed") or [False] * len(st["counts"])
        self.stock_view.set_extra(piles=st.get("piles"))     # 12-28 chan: 3장씩 쌓는 적재대 (없으면 예전 네 칸)
        self.stock_view.set_data(list(zip(st["counts"], st["heights"], failed)), st["current"],
                                 st.get("max_stack", 3), st.get("next"))
        measured = [c for c in st["counts"] if c is not None]
        have = sum(measured)
        if measured:
            # 2026-12-13: 설치 중에는 집을수록 적재대가 줄어들므로 '필요' = 아직 놓을 칸 (대기 + 실패).
            #             전에는 처음 12개와 비교해서 설치 중에 '부족'이 잘못 떴다.
            need = st["need"]
            pl = (s or {}).get("place") or {}
            cells = pl.get("cells") or []
            if any(c != P.CELL_WAIT for c in cells):
                need = sum(1 for c in cells if c in (P.CELL_WAIT, P.CELL_FAIL))
                if pl.get("phase") == "집기":     # 작업 중 칸인데 아직 못 집음 → 그 칸도 필요 (12-13 수정: 11개가 10개로 보였음)
                    need += sum(1 for c in cells if c == P.CELL_DOING)
            st = dict(st, need=need)
            short = have < st["need"]
            nf = sum(1 for x in failed if x)
            src = f"[{st['source']}] " if st.get("source") else ""
            if st.get("need"):
                head = f"{src}적재대 블록 {have}개 / 필요 {st['need']}개" + ("  ⚠ 부족" if short else "")
            else:
                head = f"{src}적재대 블록 {have}개"
                short = False
            self.lbl_stock.setText(head + (f"  (측정 실패 {nf}개 기둥은 세지 않음)" if nf else "")
                                   + ("  · 측정 중…" if st.get("measuring") else ""))
            self.lbl_stock.setStyleSheet("color: #c0392b;" if short else "color: #1e8449;")
        elif st.get("measuring"):
            self.lbl_stock.setText(f"[{st.get('source', '측정')}] 측정 중…")
            self.lbl_stock.setStyleSheet("color: #1b4f72;")
        else:
            self.lbl_stock.setText(f"필요 블록 {st['need']}개 (측정 전)")
            self.lbl_stock.setStyleSheet("")

    def update_flat(self, s):
        f, plan = s["flat"], s["plan"]
        hold = getattr(self, "flat_hold", None)          # 계획 적용 뒤 새 평탄화 전 = 빈 그림 (reset_flat_view)
        if hold is not None:
            if tuple(f.get(k) for k in self.FLAT_SIG) == hold:
                f = dict(f, pass_done=0, progress=0.0, mode=None, phase=None, step=None, before_sd=None, predict_sd=None, after_sd=None)
            else:
                self.flat_hold = None
        ratio = plan["rows"] / plan["cols"] * 0.6 if plan else 0.75
        if plan:
            self.flat_view.set_extra(rows=plan["rows"], cols=plan["cols"],      # 3D: 시공 구역 크기·인도 (V2)
                                     sides=P.plan_areas(plan))
        # 날 위치 (12-15): 관절값이 살아 있으면 관절값 → 순기구학으로 날 끝 (가상 로봇·실기 같음). 없으면 None
        nd = self.node
        blade = blade_from_joints(nd.joint_deg) if nd.joint_deg and time.time() - nd.joint_time < LINK_TIMEOUT else None
        # 12-16 chan: 다지기 띠 (2D). 상태 = 다짐판 노드가 직접 보낸 값, 없으면 작업 노드가 옮겨 담은 flat.tamp. 판 위치 = 같은 TCP 순기구학
        if not hasattr(self, "tamp_track"):                # 12-29 chan: jhk 찐막은 작업 노드가 직접 다짐 → 동작 글자 + 관절값으로
            from paving_hmi.flat_v2 import TampTrack
            self.tamp_track = TampTrack()
        tools = None
        if nd.joint_deg and time.time() - nd.joint_time < LINK_TIMEOUT:
            from paving_hmi.flat_v2 import v2_tools
            tools = v2_tools(nd.joint_deg)                      # 12-29: v2 와 같은 기준 (날끝 275.3 mm, 카메라 높이) + 공구 방향
        own = self.tamp_track.update(s.get("action", ""), tools and tools["plate"])
        tst = nd.tamp_st or f.get("tamp") or own or {}
        self.flat_view.view2d.set_tamp(tst, blade)
        v3 = getattr(self.flat_view, "view3d", None)            # 3D 는 처음 열 때 만들어짐
        if v3 is not None and hasattr(v3, "set_tamp"):
            v3.set_tamp(tst, blade)
        self.plate_tcp = tools["plate"] if tools and self.tamp_track.on else None   # 12-29 chan: 다지는 동안 다짐판 바닥 (카메라 높이)
        self.v2_blade = tools["blade"] if tools else None
        if f.get("tool") not in ("집는 중", "집음", "사용 중", "반납 중") and not self.v2_scraper():
            blade = None          # 12-15: 스크래퍼를 안 쥐었으면 날 안 그림. 12-29: v2 는 인도를 쓰는 동안 쥠 (첫 쓸기 전 "보관" 이라 안 보이던 것)
        passes = max(f.get("passes") or 1, 1)
        # 12-15: 평탄화 노드가 잰 점 토픽을 안 보내면 관절값으로 만든 점 (sand_view.ProbeRecorder) → 3D 위 칸 작업장 모래
        if not hasattr(self, "probe_rec"):
            self.probe_rec = ProbeRecorder()
        while nd.flat_logs:
            self.probe_rec.on_log(nd.flat_logs.popleft())
        rec = self.probe_rec.update(f, blade, s.get("action", ""))
        runs = nd.flat_surf or rec
        fplan = nd.flat_plan or self.probe_rec.plan
        side = "lower" if ("아래쪽" in s.get("action", "") or (plan and P.plan_areas(plan) == ["lower"])) else "upper"
        v3 = getattr(self.flat_view, "view3d", None)
        top = getattr(getattr(v3, "top", None), "side", None) if v3 else None
        if top is not None:
            v3.top.side = side
        self.flat_view.set_data(self.flat_v2_snap(s, plan, blade, runs, fplan,
                                                  (passes, f["pass_done"], f["progress"], f["tool"], ratio)))

    def flat_area_done(self, area, r, s):
        """12-29 chan: 인도 하나의 ② 가 끝남 → ② 시간 모델 (실기만 저장)."""
        took = round(r["t1"] - r["t0"], 1) if r.get("t0") and r.get("t1") else None
        real = not str(s.get("action", "")).startswith("[모의]") and not s.get("sim")
        saved = False
        if took and real and s.get("state") not in ("PAUSED", "ESTOP", "ALARM"):
            if not hasattr(self, "feta"):
                self.feta = ETA.FlatEta.load()
            saved = self.feta.learn(took, int(r.get("strokes") or 0)) and self.feta.save()
        if saved:
            self.log("INFO", f"② 평탄화 시간 모델 저장 ({ETA.FLAT_PATH}): 쓸기 한 번 {self.feta.stroke:.0f}초, 평균 {self.feta.strokes:.1f}번")
        # DB(flat_runs·flat_measures·flat_strokes) 는 DB 기록 노드가 /paving/flat_result 를 직접 받아 남김

    def v2_scraper(self):
        """12-29 chan: v2 평탄화 노드가 인도를 쓰는 중 (스크래퍼를 쥠). 다지는 중이면 아님 (다짐판을 쥠)."""
        v2 = getattr(self, "flat_v2", None)
        tt = getattr(self, "tamp_track", None)
        # 12-30 사용자 "스크래퍼 … 왜 잡은상태로 시작하냐": 인도를 시작하자마자(찍기·판정, 아직 받침에) 쥔 것으로 봤음
        #   → 그 인도의 첫 쓸기 답(phase sweep)이 온 뒤부터 끝날 때까지만 손에
        #   그리퍼 폭이 들어오면 그것으로: 받침에서 다물어 손잡이 폭이 된 순간부터 손에 (폭을 모르면 첫 쓸기 답부터)
        r = (v2.areas.get(v2.cur) or {}) if v2 and v2.cur else {}
        if r.get("state") != "run" or (tt and tt.on):
            return False
        n = getattr(self, "node", None)
        g = n.scraper_grip() if hasattr(n, "scraper_grip") else None
        return bool(r.get("swept")) if g is None else g

    def flat_v2_snap(self, s, plan, blade, runs=None, fplan=None, legacy=None):
        """12-29 chan: v2 답을 모아 2D·3D·AR 가 같이 쓰는 한 벌. 인도 하나가 끝나면 음성."""
        from paving_hmi.flat_v2 import ENDED
        blade = getattr(self, "v2_blade", None) if blade is not None else None     # 12-29: 쥔 동안만, v2 기준 날끝 + 방향
        areas = P.plan_areas(plan) if plan else []
        while self.node.flat_v2_msgs:
            m = self.node.flat_v2_msgs.popleft()
            before = {k: (v or {}).get("state") for k, v in self.flat_v2.areas.items()}
            if not self.flat_v2.feed(m, areas[0] if len(areas) == 1 else "lower"):
                continue
            if m.get("state") == "running" and getattr(self, "flat_said", None) != self.flat_v2.rid:
                self.flat_said = self.flat_v2.rid
                lim = (plan or {}).get("passes")
                self.tts.say(f"평탄화 시작합니다." + (f" 인도마다 최대 {lim}번 쓸겠습니다." if lim else ""))
            for k, r in self.flat_v2.areas.items():
                if r["state"] in ENDED and before.get(k) not in ENDED:
                    name = P.AREAS.get(k, k)
                    self.flat_area_done(k, r, s)
                    if r["state"] == "pass":
                        self.log("INFO", f"② {name} 평탄화 합격 (쓸기 {r['strokes']}번, 최대 차이 {r['worst']} mm)")
                        self.tts.say(f"{name} 평탄화 합격입니다.")
                    elif r["state"] == "swept":
                        self.log("INFO", f"② {name} 쓸기 끝 (쓸기 {r['strokes']}번, 최대 차이 {r['worst']} mm) → 다진 뒤에 판단")
                    else:
                        self.log("WARN", f"② {name} 평탄화 불합격: {r.get('reason') or ''}")
        for k in self.flat_v2.set_tamped(s["flat"].get("tamped")):
            self.log("INFO", f"② {P.AREAS.get(k, k)} {self.flat_v2.status_text(k)}")
        # 12-29 사용자 "쓸 때 실시간으로 평평해지는 것": 날이 모래 높이까지 내려와 지나간 칸만 v2 의 예상 높이로 (화면에 "예상" 표시).
        #   다짐판은 "눌리면 눌리게": 판 바닥(관절값, 카메라 높이)이 닿은 자리만 판 높이로 (끝 근처면 끝까지)
        if not hasattr(self, "flat_live"):
            from paving_hmi.flat_v2 import LiveSand
            self.flat_live = LiveSand()
        self.flat_live.update(self.flat_v2, blade, getattr(self, "plate_tcp", None))
        self.flat_snap = {"state": self.flat_v2, "areas": areas, "limit": (plan or {}).get("passes"), "blade": blade,
                          "beds": self.flat_beds, "runs": runs, "fplan": fplan, "legacy": legacy, "live": self.flat_live.out,
                          "tamp_marks": self.tamp_track.marks() if hasattr(self, "tamp_track") else [],
                          "tamp_on": bool(getattr(self, "tamp_track", None) and self.tamp_track.on),
                          "plate": getattr(self, "plate_tcp", None)}
        return self.flat_snap

    def update_place(self, s):
        plan, pl = s["plan"], s["place"]
        if not plan:
            self.place_view.set_data(0, 0, [])
            return
        rows, cols = plan["rows"], plan["cols"]
        areas = [P.AREAS[a] for a in P.plan_areas(plan)]
        no = {idx: n + 1 for n, idx in enumerate(P.plan_order(plan))}
        cells = [(CELL_COLOR[c], str(no[i])) for i, c in enumerate(pl["cells"])]
        if not hasattr(self, "place_think"):
            from paving_hmi.flat_v2 import ThinkingCard
            self.place_think = ThinkingCard(self.place_view.stack)
        self.place_think.set_think(pl.get("think"))             # 12-29 메꾸기: 2D·3D·AR 모두 위에
        self.place_view.set_extra(states=pl["cells"], phase=pl["phase"],      # 3D: 칸 상태·지금 동작 (V2)
                                  blocks=P.plan_blocks(plan))                # 12-23 chan: 칸마다 블록 방향 (2D·3D, 자리는 그대로)
        self.place_view.set_data(rows, cols, cells, pl["current"], plan["pattern"] == "running", areas)
        self.progress.setMaximum(max(P.plan_cells(plan), 1))
        self.progress.setValue(s["ok"] + s["skip"])
        cur = f"{no[pl['current']]}번 칸 · {pl['phase']}" if pl["current"] in no else "-"
        self.lbl_place.setText(f"현재: {cur}     완료 {s['ok']}   실패 {s['fail']}   건너뜀 {s['skip']}")
        self.update_eta(s)

    def make_ar(self, kind):
        """12-24 chan: AR 화면 (카메라 영상 + 투영). 상태·TCP·영상은 ar_ctx 로 10 Hz 읽음."""
        from paving_hmi.ar_view import ArView
        return ArView(kind, self.ar_ctx, CELL_COLOR, JUDGE_COLOR)

    def ar_ctx(self):
        n, g = self.node, self.node.guard
        ok = time.time() - n.status_time < LINK_TIMEOUT
        # 12-28 chan: TCP 는 관절값(100 Hz, 이동 중에도 옴) → 순기구학 으로. 두산 get_current_posx 는 이동 중 답이 늦거나 없어
        #   박스가 지난 자리에 멈춰 있었음 (12-24 실측 영상). 관절값이 없을 때만 예전 서비스 값.
        q, qt = n.joint_at(n.ar_stamp)
        if q is not None and time.time() - qt < 0.5:
            from paving_hmi.ar_view import tcp_T_from_joints
            T = tcp_T_from_joints(q)
            if T is not None:
                return {"status": n.status if ok else None, "tcp_T": T, "tcp": True, "tcp_t": qt, "jpeg": n.ar_jpeg,
                        "jpeg_t": n.ar_jpeg_t, "K": n.ar_K, "node": n, "depth": self.depth_res, "repair": self.ar_repair(),
                        "flat": getattr(self, "flat_snap", None)}
        return {"status": n.status if ok else None, "tcp": g.tcp, "tcp_t": g.t_tcp, "jpeg": n.ar_jpeg,
                "jpeg_t": n.ar_jpeg_t, "K": n.ar_K, "node": n, "depth": self.depth_res,      # 12-28 chan: ④ 깊이 줄눈
                "repair": self.ar_repair(), "flat": getattr(self, "flat_snap", None)}

    def ar_repair(self):
        """12-28 chan: AR 에 그릴 부분 보수 칸 {"nos": 화면 번호 set, "text"}. 없으면 None."""
        g = self.plan_geom()
        plan = (self.node.status or {}).get("plan")
        nos, txt, _ = self.repair_view(g[3], plan) if g else (set(), "", False)
        return {"nos": nos, "text": txt} if nos else None

    def update_eta(self, s):
        """12-24 chan: 설치 남은 시간 (eta.py). 계획·속도가 바뀌면 시뮬을 다시 돌림 (1초 안)."""
        if ETA_SIM is None:
            self.lbl_eta.setText("남은 시간: 작업 노드 패키지(paving_task)가 없어 계산 못 함")
            self.eta_send()
            return
        if not hasattr(self, "eta"):
            self.eta, self.eta_key, self.eta_saved = ETA.Eta.load(), None, True
        plan = s.get("plan")
        if not plan:
            self.lbl_eta.setText("남은 시간: 계획 없음")
            self.lbl_eta_top.setText("")
            self.eta_send()
            return
        key = (json.dumps(plan, sort_keys=True), s.get("speed_pct"))
        if key != self.eta_key:
            try:
                counts = (s.get("stock") or {}).get("counts")
                self.eta.set_sim(ETA_SIM.simulate(plan, counts, float(s.get("speed_pct") or 100.0)))
                self.eta_key = key
            except Exception as e:                  # noqa: BLE001  ETA 가 화면을 멈추면 안 됨
                self.eta_key = key
                self.eta.sim = None
                self.log("WARN", f"남은 시간 계산 실패: {e!r}")
        r = self.eta.update(s, time.monotonic())
        rd = self.insp_eta_apply(r, s, plan)           # 12-28 chan: ④ 포함 (표시만, 저장 판단은 설치 r 그대로)
        rd = self.flat_eta_apply(rd, s, plan)          # 12-29 chan (H-7): ② 포함
        self.lbl_eta.setText(ETA.text(rd))
        self.lbl_eta_top.setText(ETA.top_text(rd))    # 12-24 chan: 시작 · 남은 (1초 단위) · 종료 예정
        self.eta_send(rd)
        # 12-28 chan: task_sim 은 "[모의]" 가 없어 실기로 저장되던 것 → status.sim 도 봄
        real = not str(s.get("action", "")).startswith("[모의]") and not s.get("sim")
        if r and r["mode"] == "done" and self.eta.learned and not self.eta_saved:
            self.eta_saved = True
            saved = bool(real and self.eta.save())      # 실기 실행만 다음 초기값으로 저장
            if saved:
                self.log("INFO", f"설치 시간 모델 저장 ({ETA.MODEL_PATH}) · {ETA.text(r)}")
            self.db_pub("eta", level="INFO", text=ETA.text(r), first=r.get("first"), took=r.get("took"),
                        mae=r.get("mae"), learned=r.get("learned"), saved=saved)     # 12-28 chan: DB(eta_results)
        elif r and r["mode"] != "done":
            self.eta_saved = False

    def eta_send(self, r=None):
        """12-30 chan (사용자 "hmi 에서 시간 발행하고 UI 는 받아서"): 화면에 보이는 남은 시간 글자를 그대로 웹에 보냄. 바뀌었거나 1초 지나면."""
        node = getattr(self, "node", None)
        if node is None or not hasattr(node, "eta_pub"):
            return
        msg = {"text": self.lbl_eta.text(), "top": self.lbl_eta_top.text()}
        if r:
            msg.update({k: r.get(k) for k in ("mode", "remain", "lo", "hi")})
        now = time.monotonic()
        if msg == getattr(self, "eta_sent", None) and now - getattr(self, "eta_sent_t", 0.0) < 1.0:
            return
        self.eta_sent, self.eta_sent_t = msg, now
        try:
            node.eta_pub.publish(String(data=json.dumps(msg, ensure_ascii=False, default=float)))
        except Exception as e:                      # noqa: BLE001  보내기 실패가 화면을 멈추면 안 됨
            self.log("WARN", f"남은 시간 보내기 실패: {e!r}")

    def flat_eta_apply(self, r, s, plan):
        """12-29 chan (H-7): ② 가 켜져 있고 아직 안 끝났으면 ② 남은 시간을 더함. ③ 이 시작됐으면(설치 칸이 하나라도 끝남) 0.
        ② 시간 = FlatEta (인도마다 준비 + 쓸기 한 번 × 쓸 횟수, 실기에서 배움)."""
        steps = (plan.get("steps") or [True] * 4)
        if not r or len(steps) < 2 or not steps[1] or (s.get("ok", 0) + s.get("skip", 0)) > 0:
            return r
        if not hasattr(self, "feta"):
            self.feta = ETA.FlatEta.load()
        names = P.plan_areas(plan)
        if self.flat_v2.finished(names):
            return r
        return ETA.with_flat(r, self.flat_v2.remain(names, self.feta, plan.get("passes")))

    # ---- 12-28 chan (P-1·H-7, 사용자 "저거 붙인 거 … 전부 반영", "eta 도 포함해라")
    #   jhk a26eab8: 작업 노드(block_place_stock)가 [④ 단차 검사] 요청을 받아 깊이로 직접 잼. 다만 [시작] 흐름 안에서는
    #   ④ 를 건너뛰고(inspect:=false) 끝냄 → HMI 가 ③ 이 끝나 DONE 이 되면 같은 요청을 이어서 보냄 (작업 노드 코드는 안 건드림).
    #   ④ 를 흐름 안에서 이미 했으면(status.inspect.dz 에 값) 안 보냄. ④ 걸린 시간은 InspEta 로 배워 남은 시간에 더함.
    def insp_done_in_run(self, s):
        dz = ((s or {}).get("inspect") or {}).get("dz") or []
        return any(v is not None for v in dz)

    def insp_follows(self, s):
        """설치가 막 끝났을 때: 자동 ④ 가 이어지는지 (그러면 '모든 공정 끝' 음성과 시공 완료 창은 ④ 뒤에)."""
        return bool(getattr(self, "run_full", False) and ((s.get("plan") or {}).get("steps") or [True] * 4)[3]
                    and self.inspect_alive() and not self.insp_done_in_run(s))

    def insp_will_auto(self, s, plan):
        steps = (plan or {}).get("steps") or [True] * 4
        return bool(plan) and steps[3] and self.inspect_alive() and not getattr(self, "auto_insp_sent", False) \
            and not self.insp_done_in_run(s)

    def auto_inspect_tick(self):
        s = self.node.status or {}
        st, plan = s.get("state"), s.get("plan") or {}
        prev, self.auto_prev = getattr(self, "auto_prev", None), st
        # ④ 시간 재기 (자동·수동 모두): 측정 시작 → done. 작업자에게 묻는 동안(deciding)이 낀 검사는 안 배움
        m = self.node.insp_meas or {}
        ms = m.get("state") if self.inspect_alive() else None
        if ms in ("measuring", "deciding"):
            if getattr(self, "insp_t0", None) is None:
                self.insp_t0, self.insp_clean = time.monotonic(), True
            if ms == "deciding":
                self.insp_clean = False
        elif getattr(self, "insp_t0", None) is not None:
            took, clean, self.insp_t0 = time.monotonic() - self.insp_t0, self.insp_clean, None
            if not hasattr(self, "ieta"):
                self.ieta = ETA.InspEta.load()
            ok = ms == "done" and not m.get("error") and clean and self.ieta.learn(took)
            saved = bool(ok and not s.get("sim") and self.ieta.save())      # 실기만 저장 (설치 ETA 와 같은 규칙)
            self.log("INFO", f"④ 단차 검사 걸린 시간 {ETA.fmt(took)}" + (f" → 인도당 예상 {ETA.fmt(self.ieta.sec)}" if ok else " (학습 안 함)")
                     + (" 저장" if saved else ""))
        self.auto_inspect_retry()
        if not (st == P.DONE and prev not in (None, P.DONE) and getattr(self, "run_full", False)):
            return
        if getattr(self, "auto_insp_sent", False):       # 12-28 jhk: [시작] 한 번에 자동 ④ 는 한 번만 (완료가 다시 와도 로봇이 또 안 움직이게)
            return
        steps = plan.get("steps") or [True] * 4
        if not steps[3] or self.insp_done_in_run(s):
            return
        if not self.inspect_alive():
            self.log("WARN", "④ 단차 검사: 검사하는 노드 소식이 없어 이어서 못 함 → 연결 뒤 [④ 단차 검사]")
            return
        # 12-29 chan (버그 19): 실제로 보냈을 때만 '보냄'. 막히면 10초 동안 2초마다 다시, 그래도 안 되면 사유를 남기고 수동으로
        self.auto_insp_try = {"t0": time.time(), "t": 0.0, "plan": json.dumps(plan, sort_keys=True)}
        self.auto_inspect_retry()

    def auto_inspect_retry(self):
        a = getattr(self, "auto_insp_try", None)
        if not a or getattr(self, "auto_insp_sent", False):
            return
        now = time.time()
        s = self.node.status or {}
        # 12-30 chan (2차 점검 33): 보내기 전에 확인. 10초 넘음 · 설치 끝(DONE)이 아님 · [시작] 한 번 흐름이 아님 · 계획이 바뀜 → 버림
        if now - a["t0"] > 10.0 or s.get("state") != P.DONE or not getattr(self, "run_full", False) \
                or a.get("plan") not in (None, json.dumps(s.get("plan"), sort_keys=True)):
            self.auto_insp_try = None
            self.log("WARN", "[자동] ④ 단차 검사를 보내지 못함 (시간 초과 또는 상태가 바뀜) → 준비되면 [④ 단차 검사]를 누르세요")
            return
        if now - a["t"] < 2.0:
            return
        a["t"] = now
        self.log("INFO", "[자동] ③ 설치가 끝나 ④ 단차 검사를 이어서 요청 (작업 노드가 깊이로 잼)")
        if self.request_inspect():
            self.auto_insp_sent, self.auto_insp_try = True, None

    def insp_eta_apply(self, r, s, plan):
        """설치 남은 시간 r 에 ④ 를 더한 표시용 값."""
        if not r:
            return r
        if not hasattr(self, "ieta"):
            self.ieta = ETA.InspEta.load()
        if getattr(self, "insp_t0", None) is not None:
            left = len(getattr(self, "insp_queue", []) or []) + 1
            return ETA.with_inspect(r, self.ieta.remain(left, time.monotonic() - self.insp_t0), True)
        if self.insp_will_auto(s, plan):
            return ETA.with_inspect(r, self.ieta.remain(len(P.plan_areas(plan))))
        return r

    def defect_tick(self):
        """12-24 chan: 불량 판정 담당 노드가 보낸 블록 불량 기록을 로그에 (DB 는 db_logger 가 따로 저장)."""
        while self.node.defects:
            d = self.node.defects.pop(0)
            self.log("WARN" if d["judge"] == "defect" else "INFO", P.defect_text(d))

    CCTV_ACTIVE = (P.RUNNING, P.CALIB, P.PAUSED, P.ALARM)    # 작업이 진행 중인 상태 (이때만 알람창·안내)
    CCTV_REPEAT_S = 10.0                                     # 사람이 계속 있으면 안내를 이 간격으로 다시

    def cctv_pause(self, why):
        """12-29 chan (버그 06): 일시정지 요청 (확인은 상태가 PAUSED 로 바뀔 때 cctv_tick 이 로그)."""
        self.cctv_pause_t = time.time()
        self.node.send("pause", reason="cctv")                # 안전 정지는 권한과 관계없이 보냄
        self.log("WARN", f"[CCTV] {P.CCTV_ALARM} ({why}) → 일시정지 요청")

    def cctv_manual_job(self, s, st):
        """12-30 chan (사용자 "수동일때는 제외했지", "전부 막아 자동때처럼"): 자동 운전이 아닐 때 로봇을 움직이는 수동 동작 이름 (없으면 None).
        ④ 단차 검사 · ① 재고 측정 · 07 부분 보수 · 관절·직교 이동·홈·그리퍼 (작업 노드 manual 또는 관절이 실제로 움직임)."""
        if self.insp_busy():
            return "④ 단차 검사"
        if self.stock_busy():
            return "① 재고 측정"
        if self.repair_running():
            return "부분 보수"
        if st in P.MANUAL_STATES and ((s or {}).get("manual") or self.robot_moving() or self.manual_busy(s)):
            return "수동 이동"
        return None

    def cctv_tick(self):
        """12-28 chan (사용자 "사람이 로봇 근처를 지나가면 HMI 에 전송하고 일시정지, TTS '접근 제한 구역입니다',
        HMI 에는 알람창으로 '민간인이 작업구역 근처로 들어왔습니다'", 재개는 작업자가 [재개]).
        침입 시작 → 자동 운전 중이면 일시정지 + 알람창 + 안내. 사람이 있는 동안 [재개]·[시작]은 막음 (cmd).
        CCTV(웹)가 끊기면 로그만 (멈추지 않음: CCTV 는 보조 감시)."""
        now = time.time()
        d = self.node.cctv if now - self.node.cctv_time < P.CCTV_LINK_TIMEOUT else None
        link = d is not None and d.get("ok", False)
        if not hasattr(self, "cctv_on"):
            self.cctv_on, self.cctv_link, self.cctv_said = False, None, 0.0
        if link != self.cctv_link and (self.cctv_link is not None or link):
            self.log("INFO" if link else "WARN", "[CCTV] 연결됨" if link else
                     f"[CCTV] 감시 안 됨 ({(d or {}).get('msg') or '관제 웹 CCTV 소식 없음'})")
        self.cctv_link = link
        hit = bool(link and d.get("intrude"))
        s = self.node.status if now - self.node.status_time < LINK_TIMEOUT else None
        st = s.get("state") if s else None
        # 12-28 chan (사용자 "공정 하나만 실행할 때 안 되는 것 같은데?"): ① 재고 측정·④ 단차 검사는 작업 노드가 수동 조작으로 해서
        #   로봇이 움직여도 상태가 READY·STOPPED·DONE 그대로 → 예전엔 일시정지·팝업 없이 로그만. pause 는 RUNNING 에서만 먹혀서
        #   [정지] 와 같은 취소(stop_all: 검사·재고 취소, ④ 는 작업 노드가 로봇을 멈추고 끝냄)를 보냄. ③ 만 실행은 RUNNING 이라 예전대로 일시정지
        #   (12-28 ① 재고 측정은 멈추지도 알리지도 않던 것 → 12-30 사용자 "전부 막아 자동때처럼" 으로 ① 도 멈춤·창·안내)
        manual_job = self.cctv_manual_job(s, st)
        if hit and not self.cctv_on:
            self.cctv_on = True
            n = d.get("n_zone", 0)
            if st in (P.RUNNING, P.CALIB):
                self.cctv_pause(f"{n}명")
                what = ("작업 노드에 일시정지를 요청했습니다 (멈추면 상태가 '일시정지'로 바뀝니다).<br>"
                        "사람이 작업구역 밖으로 나간 것을 확인한 뒤 [재개]를 누르세요.")
            elif manual_job == "수동 이동":
                # 12-30 사용자 "일시정지지? 비상정지가 아니라?": 관절·직교·홈 이동은 작업 노드가 그 자리에서 move_pause, [재개] 로 이어 감
                self.cctv_pause(f"{n}명, 수동 이동")
                what = ("<b>수동 이동</b>: 작업 노드에 일시정지를 요청했습니다 (멈추면 상태가 '일시정지'로 바뀝니다).<br>"
                        "사람이 작업구역 밖으로 나간 것을 확인한 뒤 [재개]를 누르면 이어서 갑니다. [정지]는 이동을 끝냄"
                        "<br>(사람이 있는 동안 수동 동작은 모두 막힘)")
            elif manual_job:
                # 12-30 사용자 "전부 막아 자동때처럼": ④ 만 멈추던 것 → ① 재고 측정·07 부분 보수도 멈춤
                self.stop_all(f"CCTV 침입 ({manual_job})")
                self.log("WARN", f"[CCTV] {P.CCTV_ALARM} ({n}명) → {manual_job} 멈춤")
                again = {"④ 단차 검사": "[④ 단차 검사]", "① 재고 측정": "[재고 측정]", "부분 보수": "[부분 보수]"}.get(manual_job)
                what = (f"<b>{manual_job}</b>: 멈춤 요청을 보냈습니다.<br>사람이 작업구역 밖으로 나간 것을 확인한 뒤 "
                        f"{again or '그 동작'} 버튼을 다시 누르세요.<br>(사람이 있는 동안 수동 동작은 모두 막힘)")
            else:
                self.log("WARN", f"[CCTV] {P.CCTV_ALARM} ({n}명)")
                what = None
            if what and (st in self.CCTV_ACTIVE or manual_job):
                self.popup("cctv", QMessageBox.Warning, "접근 경고 (CCTV)", f"<b>{P.CCTV_ALARM}</b><br><br>{what}")
                self.tts.say(P.CCTV_TTS, urgent=True)
                self.cctv_said = now
            self.db_pub("cctv", level="WARN", text=P.CCTV_ALARM, event="in", n=n, state=st)
        elif hit and st in (P.RUNNING, P.CALIB) and now - getattr(self, "cctv_pause_t", 0.0) > 2.0:
            self.cctv_pause("사람이 있는 채로 운전 상태가 됨")      # 12-29 chan (버그 06)
        elif hit and (st in self.CCTV_ACTIVE or manual_job) and now - self.cctv_said > self.CCTV_REPEAT_S:
            self.tts.say(P.CCTV_TTS, urgent=True)             # 계속 있으면 다시 안내
            self.cctv_said = now
        if getattr(self, "cctv_pause_t", 0.0) and st == P.PAUSED:
            self.cctv_pause_t = 0.0
            self.log("INFO", "[CCTV] 작업 노드가 일시정지함 (확인)")
        if not hit and self.cctv_on:
            self.cctv_on = False
            self.log("INFO", "[CCTV] 작업구역 근처에 사람 없음 → 확인 후 [재개]")
            self.db_pub("cctv", level="INFO", text="사람 나감", event="out", n=0, state=st)

    INSP_STATE = {"idle": "요청 대기", "measuring": "측정 중", "deciding": "작업자 선택 대기", "done": "검사 끝"}

    def update_inspect(self, s):
        """④ 단차 맵. 단차 검사 노드(/paving/inspect_result) 결과가 있으면 그것, 없으면 작업 노드 상태."""
        m = self.inspect_active()
        plan = s["plan"] if s else None
        if m:
            rows, cols, n_areas = m["rows"], m["cols"], 1
            dzs, judges, cur, skip = m["dz"], m["judge"], m.get("current", -1), [False] * (m["rows"] * m["cols"])
            tol = m.get("tol") or (plan["tol"] if plan else None)
            areas = [P.AREAS[m["area"]]] if m.get("area") in P.AREAS else None   # 12-14: 검사 중인 인도
            shift = bool(plan and plan["pattern"] == "running")
            self.log_inspect(m)
            # 12-16 사용자 "번호를 1~24로 ... 앞에 블록 놓는것처럼": 양쪽 인도면 작업 노드가 모은 24칸에 지금 인도 값을 얹어 같이 보여 줌
            i0, side = 0, m.get("area") or "upper"
            if plan and (plan["rows"], plan["cols"]) == (rows, cols) and side in P.plan_areas(plan):
                n_areas, rc, ins = len(P.plan_areas(plan)), rows * cols, self.merge_inspect(s, plan, side, m)
                i0 = P.plan_areas(plan).index(side) * rc
                if len(ins["dz"]) == n_areas * rc:
                    dzs = ins["dz"][:i0] + list(dzs) + ins["dz"][i0 + rc:]
                    judges = ins["judge"][:i0] + list(judges) + ins["judge"][i0 + rc:]
                    skip = [c != P.CELL_DONE and not i0 <= i < i0 + rc for i, c in enumerate(s["place"]["cells"])]
                    cur = cur + i0 if cur >= 0 else -1
                    areas = [P.AREAS[a] for a in P.plan_areas(plan)]
                else:
                    n_areas, i0 = 1, 0
        elif plan:
            rows, cols, n_areas = plan["rows"], plan["cols"], len(P.plan_areas(plan))
            ins = s["inspect"]
            dzs, judges, cur, tol = ins["dz"], ins["judge"], ins["current"], plan["tol"]
            skip = [c != P.CELL_DONE for c in s["place"]["cells"]]   # 12-15: 안 놓인 칸(대기·실패·건너뜀)은 3D 에 블록 없음 (전엔 설치 전에도 블록이 보였음)
            areas, shift = [P.AREAS[a] for a in P.plan_areas(plan)], plan["pattern"] == "running"
        else:
            self.insp_view.set_data(0, 0, [])
            self.update_depth(None)
            self.lbl_insp.setText("단차 검사 노드·작업 노드 없음" if not self.inspect_alive() else "-")
            self.lbl_insp.setStyleSheet("color: #7f8c8d;")
            return
        no = {idx: k + 1 for k, idx in enumerate(P.install_order(rows, cols, n_areas))}   # 칸 번호 = 설치 번호
        # 12-28 chan (사용자 "윗 단차검사 숫자랑 아랫 단차검사 숫자 통일, 기준면 숫자로"): 칸 숫자 = 아래 높이 지도와 같은
        #   기준면 대비 높이(dev_mm). 깊이 결과 파일을 아직 못 읽었으면 예전처럼 옆 칸과의 단차(dz, 소수 둘째 자리)
        dev_of = self.depth_devs(plan, n_areas, m)
        near = {k + (i0 if m else 0) for k, x in enumerate((m or {}).get("near") or []) if x}   # 12-28: 허용값에서 측정 오차 안 (깊이 단차)
        rep_nos, rep_txt, rep_out = self.repair_view(rows * cols, plan)
        cells = []
        for i, (dz, j) in enumerate(zip(dzs, judges)):
            head = f"{no.get(i, '?')}번"
            if no.get(i) in rep_nos:                  # 12-28 chan: 부분 보수 중인 칸 (2D 색·글자, 3D 는 뺀 동안 블록 없음)
                cells.append((REPAIR_C, f"{head}\n{rep_txt}"))
                if rep_out and i < len(skip):
                    skip[i] = True
                continue
            dv = dev_of.get(no.get(i))
            dz = dz if dv is None else dv
            if j == P.J_NOT_INST or (j == P.J_NONE and skip[i]):
                cells.append((DARK, f"{head}\n미설치"))
            elif j == P.J_MEAS_FAIL:
                cells.append((MEASFAIL_C, f"{head}\n" + ("측정 실패" if dz is None else f"재측정 {self.dz_txt(dz, dv)}")))      # 12-28: 허용값 근처라 판정을 미룬 칸은 값도 보임
            elif j == P.J_ACCEPT:
                cells.append((ACCEPT_C, f"{head}\n통과" + (f" {self.dz_txt(dz, dv)}" if dz is not None else "")))
            else:
                cells.append((JUDGE_COLOR.get(j, GRAY), f"{head}\n" + ("-" if dz is None else self.dz_txt(dz, dv))
                               + (" 경계" if i in near else "")))   # merge jhk: 기준면 숫자(chan) + 경계 표시(jhk)
        self.insp_view.set_extra(dz=dzs, judges=judges, tol=tol, skip=skip,      # 3D: 단차 막대 높이·색 (V2)
                                 blocks=P.plan_blocks(plan))                 # 12-23 chan: 칸마다 블록 방향
        self.insp_view.set_data(rows, cols, cells, cur, shift, areas)
        self.update_depth(plan, m)                   # 12-28 chan: 아래 칸 깊이 높이 지도 (예전 롤러 단면 자리)
        vals = [abs(d) for d in dzs if d is not None]
        judged = [j for j in judges if j != P.J_NONE]
        src = ""
        if m:
            st = m.get("state", "")
            src = (f"[검사 노드 · {self.INSP_STATE.get(st, st)}"
                   + ("" if self.inspect_alive() else " · 연결 끊김") + "] ")
        tol_txt = f"허용 ±{tol:.1f} mm" if tol else "허용값 -"
        if vals or judged:
            cnt = {k: sum(1 for j in judged if j == k) for k in P.JUDGE_TEXT}
            self.lbl_insp.setText(f"{src}합격 {cnt[P.J_PASS]} · 불합격 {cnt[P.J_FAIL]} · 통과(작업자) {cnt[P.J_ACCEPT]}"
                                  f" · 측정 실패 {cnt[P.J_MEAS_FAIL]} · 미설치 {cnt[P.J_NOT_INST]}"
                                  + (f" · 경계 {len(near)}" if near else "")
                                  + (f" · 기준면에서 최대 {max(vals):.2f} mm ({tol_txt})" if vals else ""))
        else:
            self.lbl_insp.setText(f"{src}단차 {tol_txt} (설치한 블록 윗면을 눌러 높이 측정)")
        bad = bool(m) and (m.get("state") == "deciding" or not self.inspect_alive())
        self.lbl_insp.setStyleSheet("color: #c0392b;" if bad else "")

    # ---------------------------------------------------------------- 12-23 chan: 노션 H-2·H-3·H-4·P-2
    def plan_geom(self):
        """적용된 계획의 (줄, 칸, 인도 목록, 인도 하나 칸 수). 없으면 None."""
        plan = (self.node.status or {}).get("plan") if time.time() - self.node.status_time < LINK_TIMEOUT else None
        if not plan:
            return None
        return plan["rows"], plan["cols"], P.plan_areas(plan), plan["rows"] * plan["cols"]

    def merged_judges(self):
        """화면 번호(1부터) → (dz, 판정). 작업 노드 결과 + HMI 가 모은 검사 노드 결과 (merge_inspect 와 같은 규칙)."""
        g, s = self.plan_geom(), self.node.status
        if not g or not s:
            return {}
        rows, cols, areas, rc = g
        n = len(areas) * rc
        ins = s.get("inspect") or {}
        dz, jd = list(ins.get("dz") or []), list(ins.get("judge") or [])
        if len(jd) != n:
            return {}
        loc = getattr(self, "insp_local", None)
        if loc and loc["key"] == (tuple(areas), rc):
            for i in range(n):          # 12-23 chan (리뷰 11): 칸마다 가장 최근의 유효 측정 (재검사로 합격이 되면 합격)
                if loc["judge"][i] != P.J_NONE:
                    dz[i], jd[i] = loc["dz"][i], loc["judge"][i]
        order = P.install_order(rows, cols, len(areas))
        return {k + 1: (dz[idx], jd[idx]) for k, idx in enumerate(order)}

    def problem_cells(self):
        """H-2: 문제 칸 목록 {'불합격': [(번호, dz)], '측정 실패': [...], '설치 실패': [...]}."""
        out = {"불합격": [], "측정 실패": [], "설치 실패": []}
        for no, (dz, j) in sorted(self.merged_judges().items()):
            if j == P.J_FAIL:
                out["불합격"].append((no, dz))
            elif j == P.J_MEAS_FAIL:
                out["측정 실패"].append((no, dz))
        g, s = self.plan_geom(), self.node.status
        if g and s:
            rows, cols, areas, rc = g
            cells = (s.get("place") or {}).get("cells") or []
            for k, idx in enumerate(P.install_order(rows, cols, len(areas))):
                if idx < len(cells) and cells[idx] in (P.CELL_FAIL, P.CELL_SKIP):
                    out["설치 실패"].append((k + 1, None))
        return out

    def update_wait(self, s):
        """H-2: 대기 사유와 문제 칸."""
        st, al = s["state"], s.get("alarm") or {}
        m = self.node.insp_meas if self.inspect_alive() else None
        ask = (m or {}).get("ask")
        if ask and (m or {}).get("state") == "deciding":
            why = f"검사 작업자 선택 대기 ({ask.get('cell')}번 칸: {ask.get('msg', '')})"
        elif st == P.PAUSED:
            why = ("HMI 연결이 끊겨 일시정지됨 (E14). [재개]를 누르면 이어서" if al.get("code") == "HMI_LINK"
                   else "일시정지: [재개]를 기다림")
        elif st == P.ALARM:
            why = f"알람 {P.ALARM_E.get(al.get('code'), al.get('code', ''))}: 알람 패널에서 처리 방법 선택을 기다림"
        elif st == P.ESTOP:
            why = "비상정지: TP 비상정지를 풀고 [비상정지 해제]"
        elif st == P.STOPPED:
            r = s.get("resume") or {}
            where = (f" ({r['stage'] + 1}. {P.STAGES[r['stage']]}" + (f" {r['cell']}번 칸" if r.get("cell") else "") + "부터)"
                     if isinstance(r.get("stage"), int) and 0 <= r["stage"] < len(P.STAGES) else "")
            why = "정지: [시작] = 이어서 하기" + where + ", [계획 적용] = 처음부터"
        elif st == P.READY:
            why = "[시작]을 기다림"
        elif st == P.IDLE:
            why = "[계획 적용]을 기다림"
        elif st == P.DONE:
            why = "완료"
        elif s.get("manual"):
            why = s["manual"]
        else:
            why = "- (진행 중)"
        self.lbl_wait.setText(why)
        self.lbl_wait.setToolTip(why)
        pc = self.problem_cells()
        parts = []
        for k, v in pc.items():
            if v:
                parts.append(f"{k} " + ", ".join(f"{no}번" + (f"({dz:+.2f})" if dz is not None else "") for no, dz in v))
        self.lbl_problem.setText(" / ".join(parts) if parts else "없음")
        self.lbl_problem.setStyleSheet("color: #c0392b;" if parts else "")

    def offer_reinspect(self):
        """P-2 재측정·보수·완료 분기: 검사가 끝났을 때 불합격·측정 실패 칸이 있으면 다음 조치를 묻는다.
        (부분 보수 07 은 아직 로봇이 안 함 → 작업자가 고친 뒤 그 칸만 재검사)"""
        if self.insp_more() or getattr(self, "insp_manual", False):     # 12-30 사용자 "수동이든 자동이든 다 하고 한번만": 아직 검사 중
            return
        key = (self.node.insp_meas or {}).get("seq")
        if key is not None and key == getattr(self, "reinsp_offered", None):     # 작업 상태 쪽·검사 대기열 쪽이 같은 끝을 두 번 알림
            return
        self.reinsp_offered = key
        pc = self.problem_cells()
        bad = pc["불합격"] + pc["측정 실패"]
        if not bad:
            self.log("INFO", "단차 검사: 불합격·측정 실패 칸 없음 → 완료")
            return
        if getattr(self, "tts_all_wait", False) or "done" in self.popups or "done" in self.pending_popups:
            # 12-30 사용자 "왜 팝업 2번 뽑냐 다 하고 한번만": 전체 시공 끝이면 시공 완료 창 하나에 다시 볼 칸·보수 버튼까지 넣음
            self.log("WARN", "단차 검사 끝: 다시 볼 칸 " + ", ".join(f"{no}번" for no, _ in bad) + " (시공 완료 창에서 고름)")
            return
        nos = ", ".join(f"{no}번" for no, _ in bad)
        self.log("WARN", f"단차 검사 끝: 다시 볼 칸 {nos}")
        # 12-29 chan (사용자 "평탄화 빼고 전부 반영"): 같은 칸 재검사는 REINSP_MAX 번까지. 넘은 칸은 재검사 대신 보수·끝내기만
        over = [no for no, _ in bad if self.reinsp_left(no) <= 0]
        more = (f"<br><br><b>재검사 {self.REINSP_MAX}번을 넘은 칸: {', '.join(f'{n}번' for n in over)}</b> → "
                "부분 보수를 하거나 이대로 끝내세요 (보수하면 그 칸 횟수는 처음부터)") if over else ""
        btns = [("그 칸만 재검사", lambda: self.request_reinspect(None))] if len(over) < len(bad) else []
        self.popup("reinsp", QMessageBox.Question, "검사 결과: 다시 볼 칸 있음 (P-2)",
                   f"<b>불합격 {len(pc['불합격'])}칸 · 측정 실패 {len(pc['측정 실패'])}칸</b><br>{nos}<br><br>"
                   "로봇이 부분 보수(블록 빼기 → 밀기 → 다지기 → 다시 깔기)를 하거나, 손으로 고친 뒤 그 칸만 다시 검사하거나, "
                   "이대로 끝낼 수 있습니다." + more,
                   btns + [("부분 보수 (로봇)", lambda: self.ask_repair(None)),         # 12-28 chan: 07 부분 보수
                           ("이대로 끝", None)])

    REINSP_MAX = 3      # 12-29 chan (P-2): 같은 칸 재검사 횟수 한도 (전체 ④ 검사·부분 보수 뒤 처음부터)

    def reinsp_left(self, no):
        return self.REINSP_MAX - getattr(self, "reinsp_count", {}).get(no, 0)

    # ---------------------------------------------------------------- 07 부분 보수 (12-28 chan)
    # 사용자: "추가 보수가 단차검사쪽에 추가 되었는데 그거 로직 보고 팝업창에 추가 보수 버튼 추가하고 그 처리 공정 2D 3D ar에",
    #   "b둘다" → 유찬 repair 노드에 상태 토픽(repair_hmi)·요청 노드(repair_serve) 를 더하고 HMI 는 토픽으로만.
    REPAIR_RUN = ("starting", "running", "unknown")      # 12-30 chan (2차 점검 39): unknown = 시작 답이 없어 하는지 모름 (잠금 유지)

    def repair_alive(self):
        return time.time() - self.node.repair_time < 6.0

    def repair_running(self):
        r = getattr(self, "repair", None)
        return bool(r) and r.get("state") in self.REPAIR_RUN

    def repair_view(self, rc, plan):
        """④ 그림에 쓸 (보수 칸 화면 번호 set, 칸 글자, 블록을 뺀 상태인지). 보수 중이거나 끝난 지 60초 안."""
        r = getattr(self, "repair", None)
        if not r or not plan or (r.get("state") not in self.REPAIR_RUN and time.time() - r.get("t_end", 0) > 60):
            return set(), "", False
        areas = P.plan_areas(plan)
        k = areas.index(r["area"]) if r.get("area") in areas else 0
        nos = {k * rc + int(g) for g in (r.get("gone") or [r.get("cell")]) if g}
        st, stage = r.get("state"), r.get("stage")
        if st in self.REPAIR_RUN:
            txt = "보수: " + (P.REPAIR_STAGE.get(stage, "준비") + (f" {r.get('pushes')}번" if stage == "push" and r.get("pushes") else ""))
        else:
            txt = {"done": "보수 끝" + ("" if r.get("ok") else " (단차)"), "stopped": "보수 멈춤"}.get(st, "보수 실패")
        return nos, txt, st in self.REPAIR_RUN and stage in ("push", "tamp", "back")

    def ask_repair(self, screen_no=None):
        """[부분 보수 (로봇)]: 칸 하나를 골라 확인한 뒤 repair_serve 에 요청. 로봇이 움직이므로 관리자 + 확인 창."""
        if not self.require("부분 보수"):
            return
        if not self.repair_alive():
            self.log("WARN", "부분 보수: 보수 노드 소식이 없습니다 (로봇 PC 에서 ros2 run paving_inspect repair_serve)")
            return
        if self.repair_running():
            self.log("WARN", "부분 보수: 이미 보수 중입니다")
            return
        if not self.check_lock("repair", "부분 보수"):          # 12-29 chan (버그 03): 검사·재고·수동·CCTV·계획 대기와 겹치지 않게
            return
        s, m = self.node.status, self.node.insp_meas or {}
        if s and s.get("state") not in P.MANUAL_STATES:
            self.log("WARN", "부분 보수는 대기·정지·완료 상태에서만 됩니다")
            return
        if m.get("state") in ("measuring", "deciding") or self.insp_queue:
            self.log("WARN", "부분 보수: 단차 검사 중이라 요청하지 않음")
            return
        g = self.plan_geom()
        if not g:
            self.log("WARN", "부분 보수: 적용된 계획이 없음")
            return
        rows, cols, areas, rc = g
        if screen_no is None:
            pc = self.problem_cells()
            bad = pc["불합격"] + pc["측정 실패"]
            items = [f"{no}번" + (f" ({dz:+.2f})" if dz is not None else "") for no, dz in bad]
            if not items:
                items = [f"{n}번" for n in range(1, rc * len(areas) + 1)]
            with self.popups_hidden():
                it, ok = QInputDialog.getItem(self, "부분 보수", "보수할 칸 (불합격·측정 실패 칸):", items, 0, False)
            if not ok:
                return
            screen_no = int(it.split("번")[0])
        k = (screen_no - 1) // rc
        if not 1 <= screen_no <= rc * len(areas):
            self.log("WARN", f"부분 보수: {screen_no}번 칸이 계획에 없음")
            return
        area, cell = areas[k], screen_no - k * rc
        plan = (s or {}).get("plan") or {}
        p = (plan.get("patterns") or {}).get(area) or {}
        pattern = p.get("code") or p.get("id") or plan.get("pattern") or ""
        with self.popups_hidden():
            ans = QMessageBox.question(
                self, "부분 보수 (로봇이 움직임)",
                f"<b>{P.AREAS.get(area, area)} {cell}번 칸 (화면 {screen_no}번)</b> 을 로봇이 보수합니다.<br>"
                "블록 빼기 → 빈 자리 판정·스크래퍼 밀기 → 다짐판 → 다시 깔기 → 단차 판정<br><br>"
                "확인: 그리퍼가 비어 있음 · 스크래퍼·다짐판이 받침에 있음 · 도로의 블록 놓을 곳이 비어 있음 · "
                "비상정지를 누를 수 있음<br>(세로 칸이면 이웃 칸까지 함께 뺄 수 있습니다)",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes or self.repair_running():
            return
        if not self.check_lock("repair", "부분 보수") or not self.require("부분 보수"):   # 12-29 chan (버그 03): 창을 띄운 사이 바뀐 상태
            return
        s = self.node.status
        if self.insp_busy() or (s and s.get("state") not in P.MANUAL_STATES):
            self.log("WARN", "부분 보수: 확인하는 사이 다른 작업이 시작돼 요청하지 않음")
            return
        self.repair_seq = max(getattr(self, "repair_seq", 0), int(time.time() * 1000) % 10**9) + 1   # 12-29: HMI 를 다시 켜도 안 겹치게
        self.repair = {"seq": self.repair_seq, "state": "starting", "area": area, "cell": cell, "gone": [cell],
                       "stage": None, "pushes": 0, "msg": "요청 보냄", "t_req": time.time()}
        self.node.repair_req_pub.publish(String(data=json.dumps(
            {"cmd": "start", "area": area, "cell": cell, "pattern": str(pattern), "seq": self.repair_seq})))
        self.tabs.setCurrentIndex(3)
        self.log("INFO", f"[사용자] 부분 보수 요청: {P.AREAS.get(area, area)} {cell}번 (화면 {screen_no}번)")

    def stop_repair(self):
        if not self.repair_running():
            return
        self.node.repair_req_pub.publish(String(data=json.dumps({"cmd": "stop", "seq": self.repair.get("seq")})))
        self.repair["stop_t"] = time.time()
        self.log("WARN", "[사용자] 부분 보수 멈춤 요청 (로봇 정지) → 보수 노드의 멈춤 확인을 기다림")

    def repair_poll(self):
        """보수 상태 메시지 → self.repair, 단계 로그·음성, 끝나면 결과 팝업 + 그 칸 재검사 제안."""
        r = getattr(self, "repair", None)
        q = self.node.repair_msgs
        while q:
            d = q.popleft()
            if r and d.get("state") == "idle" and r.get("state") in self.REPAIR_RUN:
                # 12-29 chan (버그 15·02): 보수 노드가 '쉬는 중'이라고 함 = 우리 요청을 안 받았거나 이미 끝남
                if r.get("state") == "starting" and not r.get("accepted") and time.time() - r.get("t_req", 0) > 4.0:
                    r.update(state="fail", msg="보수 노드가 요청을 받지 않음 (요청 유실). 상태를 확인하고 다시 요청하세요",
                             t_end=time.time())
                    self.repair_done(r)
                elif r.get("stop_t") and time.time() - r["stop_t"] > 2.0:
                    r.update(state="stopped", msg="보수 노드가 쉬는 중 (멈춤 확인)", t_end=time.time())
                    self.repair_done(r)
                continue
            if not r or d.get("seq") != r.get("seq") or d.get("state") == "idle":
                continue
            r["accepted"] = True                      # 12-29 chan (버그 15): 이 요청 번호로 답이 옴
            st = d.get("state")
            if st == "exited":                        # repair_serve: 자식이 끝남. 끝 상태를 못 받았으면 실패로
                if r.get("state") in self.REPAIR_RUN:
                    d = {"state": "fail", "msg": d.get("msg") or "보수 노드가 끝남"}
                else:
                    continue
            prev = (r.get("state"), r.get("stage"), r.get("pushes"))
            r.update({k: v for k, v in d.items() if k in ("state", "area", "cell", "gone", "stage", "step", "pushes",
                                                         "judge", "msg", "ok", "holding")})
            now = (r.get("state"), r.get("stage"), r.get("pushes"))
            if now != prev:
                if r["state"] == "running" and r.get("stage"):
                    t = P.REPAIR_STAGE.get(r["stage"], r["stage"]) + (f" {r['pushes']}번째" if r["stage"] == "push" and r.get("pushes") else "")
                    self.log("INFO", f"부분 보수 {r.get('gone')}번: {t} · {r.get('msg', '')}")
                    if prev[1] != r["stage"]:
                        self.tts.say(f"부분 보수, {P.REPAIR_STAGE.get(r['stage'], '')} 단계입니다.")
                if r["state"] not in self.REPAIR_RUN:
                    r["t_end"] = time.time()
                    self.repair_done(r)
            if d.get("judge") and d.get("judge") != r.get("judge_logged"):
                r["judge_logged"] = d["judge"]
                self.log("INFO", f"부분 보수 판정: {d['judge']}")
        if r and r.get("state") == "starting" and not r.get("accepted") and time.time() - r.get("t_req", 0) > 20:
            # 12-29 chan (버그 15): 노드가 살아 있어도 요청에 대한 답이 없으면 결과 미확인
            # 12-30 chan (2차 점검 39): 예전엔 여기서 '실패'로 끝내 잠금이 풀렸음 (실제로는 움직이는 중일 수 있음)
            #   → '모름'으로 두고 다른 동작은 계속 막음 + 멈춤 요청. 보수 노드가 '쉬는 중'(idle)이라고 하면 풀림
            r.update(state="unknown", msg="보수 시작 답이 없음 (하는지 모름): 멈춤 요청을 보냈습니다. 보수 노드가 쉬는 중이라고 답하면 풀립니다")
            self.node.repair_req_pub.publish(String(data=json.dumps({"cmd": "stop", "seq": r.get("seq")})))
            r["stop_t"] = time.time()
            self.log("WARN", f"부분 보수: {r['msg']}")
            self.popup("repair", QMessageBox.Warning, "부분 보수 확인 필요",
                       f"<b>{r['msg']}</b><br>보수 노드 터미널에서 로봇이 움직이는지 확인하세요. 확인될 때까지 다른 동작은 막습니다.",
                       [("보수 멈춤", self.stop_repair), ("닫기", None)])
        elif r and r.get("state") == "unknown" and r.get("stop_t") and time.time() - r["stop_t"] > 5.0 \
                and time.time() - r.get("stop_sent", r["stop_t"]) > 5.0:
            r["stop_sent"] = time.time()                       # 답이 올 때까지 5초마다 멈춤 요청을 다시
            self.node.repair_req_pub.publish(String(data=json.dumps({"cmd": "stop", "seq": r.get("seq")})))
        run = self.repair_running()
        self.btn_repair.setEnabled(not run and self.role == "admin" and self.repair_alive())
        self.btn_repair.setToolTip("" if self.repair_alive() else "보수 노드 없음: ros2 run paving_inspect repair_serve")
        self.btn_repair_stop.setEnabled(run)

    def repair_done(self, r):
        st = r["state"]
        # 12-31 chan (bugs_1230 4번): 보수 노드는 예상 못 한 오류면 실제로 쥐었는지 안 보고 '쥔 채'로 보냄
        #   → 그리퍼 폭이 활짝 열려 있으면 안 쥔 것으로 고쳐 봄 ([다시 보수] 버튼도 이 값을 따름)
        node = getattr(self, "node", None)
        if r.get("holding") and node is not None and hasattr(node, "hand_empty") and node.hand_empty() is True:
            r["holding"] = False
            self.log("INFO", f"부분 보수: 노드는 '쥔 채'라고 했지만 그리퍼가 열려 있음 (폭 {node.hand_w:.0f} mm) → 빈 그리퍼로 봄")
        area = P.AREAS.get(r.get("area"), r.get("area"))
        if st == "done":
            ok = r.get("ok")
            self.log("INFO" if ok else "WARN", f"부분 보수 끝 ({area} {r.get('gone')}번): {r.get('msg')}")
            self.tts.say("부분 보수가 끝났습니다." + ("" if ok else " 아직 단차가 있습니다."))
        else:
            self.log("ERROR" if r.get("holding") else "WARN", f"부분 보수 {'멈춤' if st == 'stopped' else '실패'}: {r.get('msg')}")
            self.tts.say("부분 보수가 멈췄습니다. 화면을 확인해 주세요.")
        g = self.plan_geom()
        k = g[2].index(r["area"]) if g and r.get("area") in g[2] else 0
        nos = [k * g[3] + int(c) for c in (r.get("gone") or [])] if g else []
        if st == "done":                                   # 12-29 chan (P-2): 다시 깐 칸은 재검사 횟수 처음부터
            for n in nos:
                getattr(self, "reinsp_count", {}).pop(n, None)
        held = "<br><b>그리퍼에 무언가 쥔 채 멈췄습니다. 펜던트 알람을 확인하세요.</b>" if r.get("holding") else ""
        btns = [("그 칸 재검사", lambda: self.request_reinspect(", ".join(map(str, nos))))] if nos and st == "done" else []
        # 12-31 사용자 "부분 보수 중단 뜨면 다시 하게 버튼": 멈춤·실패면 같은 칸 [다시 보수] (같은 확인 창·잠금 검사를 거침).
        #   그리퍼에 무언가 쥔 채 멈췄으면 사람이 먼저 확인해야 하므로 버튼을 안 줌
        if st != "done" and not r.get("holding") and g and r.get("area") in g[2] and r.get("cell"):
            again = k * g[3] + int(r["cell"])
            btns.append(("다시 보수", lambda: self.ask_repair(again)))
        self.popup("repair", QMessageBox.Information if st == "done" and r.get("ok") else QMessageBox.Warning,
                   "부분 보수 결과", f"<b>{area} {r.get('gone')}번</b><br>{r.get('msg', '')}{held}",
                   btns + [("닫기", None)])

    def request_reinspect(self, text):
        """H-3 작업자 요청: 고른 칸만 재검사. text None 이면 불합격·측정 실패 칸. 번호 = 화면 번호(양쪽이면 1~24)."""
        if not self.require("재검사"):
            return
        s, m = self.node.status, self.node.insp_meas or {}
        if not self.inspect_alive():
            self.log("WARN", "재검사: 단차 검사 노드 없음")
            return
        if m.get("state") in ("measuring", "deciding") or self.insp_queue:
            self.log("WARN", "재검사: 검사 중이라 요청하지 않음")
            return
        if s and s.get("state") not in P.MANUAL_STATES:
            self.log("WARN", "재검사는 대기·정지·완료 상태에서만 됩니다")
            return
        if self.insp_pending or not self.check_lock("inspect", "재검사"):    # 12-29 chan (버그 04): ④ 버튼과 같은 잠금
            return
        if getattr(self, "cctv_on", False):
            self.log("WARN", f"[CCTV] {P.CCTV_ALARM} 사람이 나간 뒤 다시 요청하세요 (재검사 안 함)")
            return
        g = self.plan_geom()
        if not g:
            self.log("WARN", "재검사: 적용된 계획이 없음")
            return
        rows, cols, areas, rc = g
        if text is None:
            pc = self.problem_cells()
            nos = sorted(no for no, _ in pc["불합격"] + pc["측정 실패"])
        else:
            try:
                nos = sorted({int(t) for t in text.replace(" ", "").split(",") if t})
            except ValueError:
                self.log("WARN", f"재검사: 칸 번호를 못 읽음 '{text}' (예: 3, 7, 15)")
                return
        nos = [n for n in nos if 1 <= n <= rc * len(areas)]
        over = [n for n in nos if self.reinsp_left(n) <= 0]          # 12-29 chan (P-2): 횟수 한도
        if over:
            self.log("WARN", f"재검사 {self.REINSP_MAX}번을 넘어 뺌: {', '.join(f'{n}번' for n in over)} "
                             "(부분 보수하거나 [④ 단차 검사]로 전체를 다시 재면 처음부터)")
            nos = [n for n in nos if n not in over]
        if not nos:
            self.log("INFO", "재검사할 칸이 없음")
            return
        by_area = {}
        for n in nos:
            k = (n - 1) // rc
            by_area.setdefault(k, []).append(n - k * rc)          # 인도 안 설치번호 (검사 노드 cell_id)
        ks = sorted(by_area)
        # 12-30 chan (2차 점검 17): 작업 노드 깊이 검사는 고른 칸만이 아니라 그 인도 전체를 다시 잼 → 보내기 전에 알리고 물음
        ask = getattr(self, "confirm", None)
        if ask and not ask("재검사", f"고른 칸: {', '.join(f'{n}번' for n in nos)}<br><br>"
                                    f"깊이 검사는 <b>{', '.join(P.AREAS.get(areas[k], areas[k]) for k in ks)} 전체</b>를 다시 재고, "
                                    "다른 칸의 판정도 새 값으로 바뀝니다. 재검사 횟수는 고른 칸만 셉니다.<br><br>재검사할까요?"):
            self.log("INFO", "재검사 취소")
            return
        self.insp_queue = [(areas[k], k * rc, j < len(ks) - 1, by_area[k]) for j, k in enumerate(ks)]
        self.insp_started, self.insp_manual = False, True
        self.send_next_inspect(None)
        self.tabs.setCurrentIndex(3)
        self.log("INFO", f"[사용자] 재검사 요청: {', '.join(f'{n}번' for n in nos)} (그 인도 전체를 다시 잼)")

    def confirm(self, title, html):
        """예/아니요 확인 (떠 있는 알림창은 잠깐 숨김)."""
        with self.popups_hidden():
            box = QMessageBox(QMessageBox.Question, title, html, QMessageBox.Yes | QMessageBox.No, self)
            box.setDefaultButton(QMessageBox.No)
            return box.exec_() == QMessageBox.Yes

    def update_depth(self, plan, m=None):
        """12-28 chan: 작업 노드가 깊이로 잰 결과 파일(inspect_result 의 csv = …/depth_시각.json)을 읽어 ④ 2D·3D 아래 칸과 AR 에.
        파일은 같은 PC 에 있어야 함 (사용자 "a": 팀원 코드 안 고침). 다 읽기 전·없으면 안내 글자만."""
        q = self.node.insp_files
        while q:
            seq, area, path = q.popleft()
            if not self.insp_is_old({"seq": seq, "area": area}) and self.depth.want(path):
                self.log("INFO", f"단차 높이 지도 읽는 중 ({P.AREAS.get(area, area)}): {os.path.basename(path)}")
        if not plan:
            res, names, per, note = [], [], 0, ""
        else:
            m = m or {}
            path = m.get("csv")
            areas = P.plan_areas(plan)
            res, per = self.depth.results(areas), plan["rows"] * plan["cols"]
            names = [P.AREAS.get(a, a) for a in areas]
            err = self.depth.err.get(path) if path else None
            note = (f"깊이 결과 파일을 못 읽음: {err}" if err else
                    "깊이 단차 높이 지도: 검사가 끝나면 보입니다" + ("" if not path or str(path).endswith(".json")
                                                              else " (이번 결과는 깊이 검사가 아님)"))
            if err and getattr(self, "depth_err_logged", None) != path:
                self.depth_err_logged = path
                self.log("WARN", f"단차 높이 지도: {err}")
        self.depth_res = (res, per)
        sig = (tuple(d["path"] if d else None for d in res), tuple(names), per)
        if sig != getattr(self, "depth_sig", None):           # 12-28 chan: 바뀔 때만 웹으로 (사용자 "웹UI에도 반영")
            self.depth_sig = sig
            self.depth_seq = getattr(self, "depth_seq", 0) + 1
            try:
                from paving_hmi.depth_view import encode
                self.node.depth_pub.publish(String(data=json.dumps(encode(res, names, per, self.depth_seq))))
            except Exception as e:                  # noqa: BLE001  웹으로 못 보내도 HMI 는 계속
                self.log("WARN", f"단차 높이 지도 웹 전송 실패: {e!r}")
        self.insp_view.view2d.set_depth(res, names, per, note)
        if self.insp_view.view3d is not None:
            self.insp_view.view3d.set_depth(res, names, per, note)

    @staticmethod
    def dz_txt(dz, dv):
        """12-28 chan: 위 칸 격자 숫자. 기준면 대비 높이면 아래 높이 지도와 같이 소수 첫째 자리."""
        return f"{dz:+.1f}" if dv is not None else f"{dz:+.2f}"

    def depth_devs(self, plan, n_areas, m=None):
        """12-28 chan: HMI 칸 번호(1부터) → 깊이 결과의 기준면 대비 높이 dev_mm (잰 칸만). 위 칸 격자 숫자용."""
        if not plan:
            return {}
        from paving_hmi.depth_view import J_OK, hmi_no
        areas = P.plan_areas(plan)
        per = plan["rows"] * plan["cols"]
        if n_areas != len(areas):                    # 검사 노드 결과 한 인도만 보이는 경우: 번호 1부터
            side = (m or {}).get("area") or areas[0]
            pairs = [(0, self.depth.results([side])[0])]
        else:
            pairs = list(enumerate(self.depth.results(areas)))
        out = {}
        for k, d in pairs:
            for cid, c in ((d or {}).get("cells") or {}).items():
                if c.get("status") == J_OK and c.get("dev_mm") is not None:
                    out[hmi_no(k, cid, per)] = float(c["dev_mm"])
        return out

    def insp_is_old(self, m):
        """12-23 chan (리뷰 12·13): 새 계획을 승인하기 전에 이미 있던(retained) 검사 결과인가."""
        return self.insp_ignore is not None and (m.get("seq"), m.get("area")) == self.insp_ignore

    def merge_inspect(self, s, plan, side, m):
        """12-23 chan (HMI 버그 A5): 양쪽 인도 결과 모음. 작업 노드는 자기가 맡긴 검사만 모아서, HMI [단차 검사]로
        양쪽을 재면 아래쪽을 재는 동안·끝난 뒤 위쪽 결과가 화면(2D·3D)에서 사라졌음 → 검사 노드 결과를 인도마다 여기에도 모음."""
        areas, rc = P.plan_areas(plan), plan["rows"] * plan["cols"]
        n = len(areas) * rc
        key = (tuple(areas), rc)
        loc = getattr(self, "insp_local", None)
        if not loc or loc["key"] != key:
            loc = self.insp_local = {"key": key, "dz": [None] * n, "judge": [P.J_NONE] * n}
        if side in areas and len(m.get("dz") or []) == rc and not self.insp_is_old(m):
            i0 = areas.index(side) * rc
            for k in range(rc):        # 12-23 chan (리뷰 11): 잰 칸만 덮음 (부분 재검사에서 안 잰 칸의 예전 판정 유지)
                if m["judge"][k] != P.J_NONE:
                    loc["dz"][i0 + k], loc["judge"][i0 + k] = m["dz"][k], m["judge"][k]
        ins = s["inspect"]
        if len(ins["dz"]) != n:
            return ins
        use = [loc["judge"][i] != P.J_NONE for i in range(n)]      # 최근 HMI 검사 결과가 먼저
        return {"dz": [loc["dz"][i] if u else ins["dz"][i] for i, u in enumerate(use)],
                "judge": [loc["judge"][i] if u else ins["judge"][i] for i, u in enumerate(use)],
                "current": ins.get("current", -1)}

    def inspect_notes(self, m):
        """검사 노드 칸별 메모. 두드려 넣기를 미리 계산해서 못 한다고 본 칸, 두드려도 실패한 칸은 팝업으로 알린다.
        (paving_inspect inspector._repress: fixable() 가 아니면 '꺼진 블록은 repress 불가', INSERT_FAIL 등)"""
        notes, sts = m.get("notes") or [], m.get("status") or []
        no = {idx: k + 1 + m.get("no_offset", 0) for k, idx in enumerate(P.install_order(m["rows"], m["cols"]))}
        for i, note in enumerate(notes):
            if not note or not self.changed(f"insp_note_{i}", (m.get("seq"), note)):
                continue
            st = sts[i] if i < len(sts) else None
            cell = no.get(i, "?")
            if st == "PASS":
                self.log("INFO", f"단차 검사 {cell}번 칸: {note}")
                continue
            if "repress 불가" in note:
                title, head = "두드려 넣기 불가", f"{cell}번 칸은 두드려서 고칠 수 없습니다"
            elif st == "INSERT_FAIL":
                title, head = "두드려 넣기 실패", f"{cell}번 칸을 두드려 넣지 못했습니다"
            else:
                title, head = "단차 검사 알림", f"{cell}번 칸"
            self.log("WARN", f"[단차 검사] {head}: {note}")
            self.popup(f"insp_note_{i}", QMessageBox.Warning, f"{title} ({cell}번 칸)",
                       f"<b>{head}</b><br>{note}<br><br>검사는 다음 칸으로 계속합니다.<br>"
                       "검사가 끝나면 이 칸의 블록을 빼고 다시 설치(재설치)하거나, 상태를 확인하세요.")

    def log_inspect(self, m):
        """검사 노드 상태가 바뀔 때 로그."""
        if self.changed("insp_seq_state", (m.get("seq"), m.get("state"))):
            st = m.get("state")
            if st == "measuring":
                self.log("INFO", "단차 검사 시작")
            elif st == "done" and m.get("refused"):     # 12-30 chan (2차 점검 16): 거절 (이전 결과 그대로)
                self.log("WARN", m.get("msg") or "단차 검사 거절")
            elif st == "done":
                sm = m.get("summary")
                self.log("INFO", "단차 검사 끝" + (f": {sm}" if isinstance(sm, str) else "")
                         + (f" (CSV {m['csv']})" if m.get("csv") else ""))
        cur = m.get("current", -1)
        if self.changed("insp_cur", (m.get("seq"), cur)) and cur is not None and cur >= 0 and m.get("state") == "measuring":
            no = {idx: k + 1 for k, idx in enumerate(P.install_order(m["rows"], m["cols"]))}
            self.log("INFO", f"단차 검사: {no.get(cur, 0) + m.get('no_offset', 0)}번 칸 측정 중")
        self.inspect_notes(m)
        if self.changed("insp_link", self.inspect_alive()) and not self.inspect_alive():
            self.log("WARN", "단차 검사 노드 소식이 끊겼습니다")

    def update_robot(self, s):
        self.lbl_robot.setText(s["robot_state"])
        self.lbl_action.setText(s["action"] or "-")
        self.lbl_action.setToolTip(s["action"] or "")
        self.lbl_height.setText(f"바닥 위 {s['height']:.1f} mm")
        g, sp = s.get("gripper_closed"), s.get("speed_pct")
        self.lbl_grip.setText(("-" if g is None else ("닫힘 (잡음)" if g else "열림"))
                              + ("" if sp is None else f"   ·   속도 {sp:.0f} %"))
        if sp is not None and not self.sl_speed.isSliderDown() and self.changed("speed_pct", sp):
            self.sl_speed.blockSignals(True)
            self.sl_speed.setValue(int(sp))
            self.lbl_speed.setText(f"{int(sp)} %")
            self.sl_speed.blockSignals(False)
        # 힘 모니터 (2026-12-14): 단계마다 바뀌던 작업 노드 값 대신 고정선 경고 8 N / 위험 9 N (protocol)
        g = self.node.guard
        if g.available:      # 12-16 사용자 "실시간으로 띄우고 늦게 들어온 값은 버리자": 두산 힘만 그림 (update_force_live).
            return           #   전엔 두산 값이 1 s 끊기면 작업 노드 접촉 힘으로 바꿔 그려서, DB 힘이 멈춰도 화면은 움직였음
        # 두산 힘 값이 안 들어오면 (패키지 없음·서비스 없음) 예전처럼 작업 노드가 보내는 접촉 힘을 그림
        f, lim, warn = s["force"], P.FORCE_DANGER_N, P.FORCE_WARN_N
        self.lbl_force.setText(f"현재 {f:.1f} N  /  경고 {warn:.1f} N  /  위험 {lim:.1f} N")
        self.lbl_force.setStyleSheet("color: #b9770e; font-weight: bold;" if warn <= f < lim
                                     else "color: #c0392b; font-weight: bold;" if f >= lim else "")
        if self.changed("force_warn_on", f >= warn) and f >= warn:
            self.log("WARN", f"힘 경고: {f:.1f} N (경고선 {warn:.1f} N, 위험선 {lim:.1f} N)")
        self.graph.add(f, lim, warn)

    def update_alarm(self, task_alarm, insp_alarm=None):
        """12-23 chan (리뷰 14·15): 작업 알람·검사 질문을 출처별로 따로 다룸.
        팝업은 (출처, 번호)가 새로 생길 때만 띄움 → 같은 알람의 값만 바뀌면 알람 칸만 고치고, 사용자가 X 로 닫으면 다시 안 뜸.
        출처의 알람이 없어지면 그 출처 팝업만 닫음. 알람 칸은 작업 알람이 먼저."""
        if task_alarm is not None:
            task_alarm = dict(task_alarm, source="task")
        self.cur_alarms = {"task": task_alarm, "inspect": insp_alarm}
        for src, a, kind in (("task", task_alarm, "alarm"), ("inspect", insp_alarm, "alarm_insp")):
            ident = (src, a.get("id")) if a else None
            if ident != self.alarm_shown.get(src):
                self.alarm_shown[src] = ident
                if a:
                    self.popup_alarm(a, kind)
                else:
                    self.close_popup(kind)
        alarm = task_alarm or insp_alarm
        self.cur_alarm = alarm
        key = json.dumps(alarm, sort_keys=True) if alarm else None
        if key == self.alarm_key:
            return
        self.alarm_key = key
        while self.alarm_btns.count():                    # 선택 버튼 다시 만들기
            w = self.alarm_btns.takeAt(0).widget()
            if w:
                w.deleteLater()
        if not alarm:
            self.lbl_alarm.setText("알람 없음")
            self.lbl_alarm.setStyleSheet("color: #1e8449; padding: 6px;")
            return
        self.lbl_alarm.setText(f"<span style='font-size:14pt; font-weight:bold'>{html.escape(alarm_title(alarm))}</span>"
                               f"<br>{html.escape(alarm['msg'])}")
        self.lbl_alarm.setStyleSheet("background: #fadbd8; color: #922b21; padding: 6px; border-radius: 6px;")
        if alarm["code"] == "INSPECT_CHECK":
            self.lbl_alarm.setText(html.escape(alarm["msg"]))
            self.lbl_alarm.setStyleSheet("background: #d6eaf8; color: #1b4f72; padding: 6px; border-radius: 6px;")
            self.log("INFO", alarm["msg"])
        else:
            self.log("ERROR", f"알람 {alarm_title(alarm)} {alarm['msg']}")
        for name in alarm.get("actions", []):
            b = QPushButton(P.ACTIONS.get(name, name))
            b.setObjectName(f"act_{name}")
            b.setMinimumHeight(40)
            b.setFont(QFont(FONT, 11, QFont.Bold))
            b.setStyleSheet("QPushButton { background: #fdebd0; border: 1px solid #e67e22; border-radius: 6px; }")
            b.setEnabled(name == "stop" or self.role is not None)      # 로그인 전에는 정지만
            b.clicked.connect(lambda _, n=name, a=alarm: self.answer(a, n))
            self.alarm_btns.addWidget(b)

    # ---------------------------------------------------------------- 안전 감시
    def dsr_tick(self):
        """두산 컨트롤러 오류(E08)와 연결 끊김(E09). 운전 중이면 작업 노드가 알람으로 멈춘다."""
        while self.node.dsr_events:
            kind, m = self.node.dsr_events.pop(0)
            if kind == "error":
                level = DSR_LEVEL.get(m.level, "ERROR")
                detail = " / ".join(x for x in (m.msg1, m.msg2, m.msg3) if x)
                text = f"{DSR_GROUP.get(m.group, m.group)} 코드 {m.code}" + (f": {detail}" if detail else "")
                self.log(level, f"[E08 두산 {level}] {text}")
                if m.level < 3:
                    continue
                self.node.send("robot_error", msg=text)
                self.stop_all("두산 오류", estop=True)        # 12-23 chan (리뷰 5)
                if "fault" not in self.popups:
                    self.popup("dsr_error", QMessageBox.Critical, "두산 로봇 오류 (E08)",
                               f"<b>두산 컨트롤러 오류</b><br>{text}<br><br>"
                               "TP 화면에서 오류 내용을 확인하고 원인을 없앤 뒤 진행하세요.",
                               [("작업 정지", lambda: self.cmd("stop", "WARN", "두산 오류로 작업 정지")), ("닫기", None)])
            else:
                self.log("ERROR", "[E09] 로봇 연결이 끊겼습니다 (두산 컨트롤러)")
                self.node.send("robot_disconnected", msg="컨트롤러 연결 끊김")
                self.stop_all("로봇 연결 끊김", estop=True)   # 12-23 chan (리뷰 5)
                self.popup("dsr_link", QMessageBox.Critical, "로봇 연결 끊김 (E09)",
                           "<b>로봇 컨트롤러와 연결이 끊겼습니다</b><br>"
                           "이더넷 케이블과 컨트롤러 전원을 확인하고 bringup 을 다시 실행하세요.<br>"
                           "다시 연결되기 전에는 [재시도]하지 마세요.",
                           [("작업 정지", lambda: self.cmd("stop", "WARN", "로봇 연결 끊김으로 작업 정지")), ("닫기", None)])

    # ---------------------------------------------------------------- 종료 (2026-12-14)
    def keyPressEvent(self, e):
        """12-23 chan (사용자 "전체화면 최적화"): F11 = 전체화면 켜기·끄기."""
        if e.key() == Qt.Key_F11:
            self.toggle_fullscreen()
            return
        super().keyPressEvent(e)

    def closeEvent(self, event):
        """창을 닫으면 확인 → 로봇이 일하는 중이면 먼저 멈춤 → HMI 종료.
        launch(block_place_hmi)로 띄웠으면 HMI 가 끝날 때 launch 가 다른 노드(작업·평탄화·검사·DB·웹)도 모두 끈다."""
        if self.closing:
            event.accept()
            return
        busy = self.busy_for_exit()
        with self.popups_hidden():
            ans = QMessageBox.question(
                self, "HMI 종료",
                "HMI를 끄면 같이 띄운 노드(작업·평탄화·검사·DB 기록·웹)가 모두 꺼집니다."
                + ("\n\n지금 작업 중입니다. 로봇을 먼저 멈춘 뒤 끕니다." if busy else "") + "\n\n끌까요?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            event.ignore()
            return
        self.shutdown("창 닫기")
        event.accept()

    def busy_for_exit(self):
        s = self.node.status
        return (bool(s) and (s.get("state") in (P.RUNNING, P.PAUSED, P.ALARM, P.CALIB) or bool(s.get("manual")))) \
            or self.insp_busy() or self.stock_busy() or self.repair_running() or self.robot_moving()      # 12-29 chan (버그 02·07)

    def shutdown(self, why):
        """12-23 chan (리뷰 5): 창 닫기·Ctrl+C·종료 신호 공통. 새 명령·팝업 금지 → 일하는 중이면 작업 노드·검사·재고 정지 +
        두산 급정지 → 급정지 결과를 0.5 s 기다려 기록 → 종료."""
        if self.closing:
            return
        busy = self.busy_for_exit()
        self.closing = True
        for k in list(self.popups):
            self.close_popup(k)
        self.pending_popups.clear()
        if busy:
            self.node.send("stop")
            self.stop_all("HMI 종료", estop=False)
            sent = self.node.guard.stop_robot()
            self.log("WARN", f"HMI 종료({why}): 작업 정지 요청" + (" + 로봇 급정지 요청" if sent else " (급정지 서비스 없음)"))
        self.log("INFO", f"HMI 종료 ({why}, {self.node.user or '로그인 안 함'})")
        self.node.send("hmi_exit")                                   # 기록용
        exe = getattr(self.node, "exe", None)                       # 12-23 chan: main 의 executor 로 (노드는 executor 하나에만)
        t0 = time.time()
        while time.time() - t0 < 0.5 and rclpy.ok():                # 위 메시지가 나가고 급정지 답이 오도록 잠깐 돌림
            exe.spin_once(timeout_sec=0.05) if exe else rclpy.spin_once(self.node, timeout_sec=0.05)
        if busy:
            ok = self.node.guard.stop_ok
            self.log("INFO" if ok else "ERROR", "급정지 결과: " + ("받아들여짐" if ok else "확인 안 됨 (TP 확인)" if ok is None
                                                                     else "실패"))
        QApplication.instance().quit()

    # ---------------------------------------------------------------- 로그인 (2026-12-14)
    def eventFilter(self, obj, ev):
        if ev.type() in (QEvent.MouseButtonPress, QEvent.KeyPress, QEvent.Wheel, QEvent.TouchBegin):
            self.last_input = time.time()
        return False

    def idle_check(self):
        """12-29 chan: 입력 없이 auth.IDLE_LOGOUT_MIN 분이 지나면 로그아웃 (권한만, 로봇·작업은 그대로)."""
        if auth.idle_logout_due(self.role, time.time() - self.last_input):
            self.log("WARN", f"{auth.IDLE_LOGOUT_MIN:g}분 동안 입력이 없어 자동 로그아웃 (작업은 그대로)")
            self.logout_why = "auto"                            # 12-29 chan: DB 세션 표 (user_sessions) 에 끝난 이유
            self.set_user(None, None)

    def login_toggle(self):
        if self.role:
            self.set_user(None, None)
        else:
            self.login_dialog()

    def login_dialog(self):
        dlg = LoginDialog(self)
        with self.popups_hidden():
            if dlg.exec_() == QDialog.Accepted:
                self.set_user(dlg.user, dlg.role)
        for kind, args in list(self.pending_popups.items()):     # 12-23 chan: 로그인 동안 미룬 팝업 (그 사이 풀린 건 이미 빠짐)
            self.pending_popups.pop(kind, None)
            if kind in ("alarm", "alarm_insp"):
                # 12-23 chan (리뷰 21): 알람은 지금도 그 알람인지 다시 확인 → 다음 갱신에서 지금 알람으로 다시 띄움
                self.alarm_shown.pop("task" if kind == "alarm" else "inspect", None)
                continue
            self.popup(kind, *args)

    def popups_hidden(self):
        """12-23 chan (리뷰 21): 로그인·계획·확인 창을 띄우는 동안 이미 떠 있는 항상 위 팝업을 잠깐 숨김."""
        win = self

        class _Ctx:
            def __enter__(self):
                self.boxes = [b for b in win.popups.values() if b.isVisible()]
                for b in self.boxes:
                    b.hide()

            def __exit__(self, *_):
                for b in self.boxes:
                    if b in win.popups.values():
                        b.show()
                return False
        return _Ctx()

    def set_user(self, user, role):
        prev = self.node.user
        self.role, self.node.user = role, user
        if user:
            self.lbl_user.setText(f"{user} ({auth.ROLE_TEXT[role]})")
            self.lbl_user.setStyleSheet("color: #1b4f72;" if role == "admin" else "color: #1e8449;")
            self.btn_login.setText("로그아웃")
            self.log("INFO", f"로그인: {user} ({auth.ROLE_TEXT[role]})")
            self.node.send("login", role=role)                 # 기록용 (작업 노드는 무시)
        else:
            self.lbl_user.setText("로그인 안 됨")
            self.lbl_user.setStyleSheet("color: #7f8c8d;")
            self.btn_login.setText("로그인")
            self.log("INFO", f"로그아웃: {prev}")
            if self.plan_wait and self.plan_wait.get("then"):      # 12-23 chan (리뷰 2): 로그아웃이면 예약 시작 버림
                self.plan_wait["then"] = None
                self.log("WARN", "로그아웃: 예약된 시작 취소")
            if getattr(self, "auto_insp_try", None):            # 12-30 chan (2차 점검 33)
                self.auto_insp_try = None
                self.log("WARN", "로그아웃: 자동 ④ 단차 검사 예약 취소")
            self.node.send("logout", user=prev, why=getattr(self, "logout_why", None) or "manual")
            self.logout_why = None
        self.apply_role()

    def apply_role(self):
        """역할에 따라 상태와 상관없는 위젯을 잠근다 (상태에 따라 바뀌는 버튼은 update_buttons)."""
        adm = self.role == "admin"
        for w in (self.chk_guard, self.sp_gforce, self.sp_gtorque):
            w.setEnabled(adm)
        self.btn_fzero.setEnabled(self.role is not None)
        self.alarm_key = None                                  # 알람 버튼을 새 권한으로 다시 만듦

    def force_rezero(self, why):
        """다음에 받는 힘 값을 기준값으로 잡게 한다."""
        self.force_zero, self.force_zero_why = None, why

    def update_force_live(self):
        """상시 힘 (2026-12-14): 새 두산 툴 힘이 들어올 때마다 |F - 기준값| 을 그래프·글자에 표시.
        표시선은 경고 8 N / 위험 9 N (protocol). 이 값으로 로봇을 멈추지는 않는다 (안전 감시는 기준값 없이 40 N)."""
        g = self.node.guard
        # 12-15 실측 "측정 안 할 때 0 으로": 동기 이동 중엔 두산 힘 값이 안 와서(값 없음) 마지막 값(3~4 N)이 계속 떠 있었음
        #   → 값이 0.3 s 넘게 안 오면 0 N 과 "값 지연" 으로 표시 (멈춘 값을 힘으로 보이지 않게)
        if g.available and getattr(self, "_force_on", False) and g.force_stale():
            self.force_rel = None
            if self.changed("force_stale_lbl", True):
                self.lbl_force.setText(f"현재 값 없음 (지연·미수신: 이동 중 측정 안 됨)  /  경고 {P.FORCE_WARN_N:.1f} N  /  위험 {P.FORCE_DANGER_N:.1f} N")
                self.lbl_force.setStyleSheet("color: #7f8c8d;")
                self.changed("force_warn_on", False)
            now = time.time()
            if now - getattr(self, "_t_stale_graph", 0.0) >= 0.1:
                self._t_stale_graph = now
                self.graph.add(None, P.FORCE_DANGER_N, P.FORCE_WARN_N)
            return
        if not g.available or g.force_vec is None or g.t_force <= self.force_seen:
            return
        self.changed("force_stale_lbl", False)
        self.force_seen = g.t_force
        if self.force_zero is None:
            self.force_zero = list(g.force_vec)
            self.log("INFO", f"힘 기준값 잡음 ({self.force_zero_why}): Fx {self.force_zero[0]:+.1f} "
                             f"Fy {self.force_zero[1]:+.1f} Fz {self.force_zero[2]:+.1f} N")
        f = math.sqrt(sum((a - b) ** 2 for a, b in zip(g.force_vec, self.force_zero))) + g.test_force
        self.force_rel = f
        lim, warn = P.FORCE_DANGER_N, P.FORCE_WARN_N
        self.lbl_force.setText(f"현재 {f:.1f} N  /  경고 {warn:.1f} N  /  위험 {lim:.1f} N")
        self.lbl_force.setStyleSheet("color: #b9770e; font-weight: bold;" if warn <= f < lim
                                     else "color: #c0392b; font-weight: bold;" if f >= lim else "")
        if self.changed("force_warn_on", f >= warn) and f >= warn:
            self.log("WARN", f"힘 경고: {f:.1f} N (경고선 {warn:.1f} N, 위험선 {lim:.1f} N)")
        self.graph.add(f, lim, warn)

    def robot_busy(self):
        """12-23 chan (HMI 버그 A3·B2·B4): 힘 감시를 켤 때. 예전엔 작업 노드 RUNNING·CALIB 일 때만 켜서
        일시정지 뒤 끝까지 가는 동작, 수동 조작(홈·관절·재고 측정), HMI [단차 검사]·[재고 측정] 동안 툴 힘·외력 정지가 없었음.
        로봇이 움직임(두산 MOVING)도 보고, 꺼질 때는 3 s 늦게 (동작 사이 잠깐 멈춤에 껐다 켰다 하지 않게)."""
        s = self.node.status if time.time() - self.node.status_time < LINK_TIMEOUT else None
        im = self.node.insp_meas if self.inspect_alive() else None
        sm = self.node.stock_meas if self.stock_alive() else None
        busy = (self.working()
                or bool(s and (s.get("state") == P.PAUSED or s.get("manual")))
                or bool(im and (im.get("state") in ("measuring", "deciding") or (im.get("roller") or {}).get("held")))
                or bool(sm and sm.get("state") == "measuring")
                or self.node.guard.state == 2)                 # 2 = MOVING (guard.ROBOT_STATE)
        now = time.time()
        if busy:
            self._busy_t = now
        return now - getattr(self, "_busy_t", 0.0) < 3.0

    def working(self):
        """작업 노드가 작업 중(RUNNING·CALIB)이고 연결돼 있음."""
        s = self.node.status
        return bool(s) and s.get("state") in (P.RUNNING, P.CALIB) and time.time() - self.node.status_time < LINK_TIMEOUT

    def force_idle(self):
        """작업 중이 아닐 때 힘 표시: 0 N (두산 힘 값을 읽지 않음, 2026-12-14)."""
        self.force_rel = None
        if self.changed("force_idle_lbl", True):
            self.lbl_force.setText(f"현재 0.0 N (로봇이 움직일 때만 측정)  /  경고 {P.FORCE_WARN_N:.1f} N  /  위험 {P.FORCE_DANGER_N:.1f} N")
            self.lbl_force.setStyleSheet("color: #7f8c8d;")
            self.changed("force_warn_on", False)
        now = time.time()
        if now - getattr(self, "_t_idle_graph", 0.0) >= 0.1:
            self._t_idle_graph = now
            self.graph.add(0.0, P.FORCE_DANGER_N, P.FORCE_WARN_N)

    def guard_tick(self):
        self.dsr_tick()
        g = self.node.guard
        # 툴 힘·관절 외력은 작업 중일 때만 읽음 (2026-12-14: 두산 컨트롤러 요청 줄이기). 로봇 상태는 항상 읽음
        on = self.robot_busy()       # 12-23 chan (A3·B2·B4): 작업 중만이 아니라 로봇이 움직일 수 있는 동안 모두
        self._force_on = on
        if self.changed("force_on", on):
            g.set_force_on(on)
            self.changed("force_idle_lbl", False)
            if on:
                self.force_rezero("작업 시작 (힘 측정 켬)")
            self.log("INFO", "힘 측정 켬 (작업 중)" if on else "힘 측정 끔 (작업 중 아님, 0 N 표시)")
        ts = getattr(self.node, "tamp_st", None) or {}     # 12-16: 다짐판 누르는 중이면 정지 기준 guard.TAMP_PRESS_FORCE_STOP (12-24: 80 N)
        # 12-23 chan (리뷰 9): 다짐 노드 소식이 2 s 넘게 없으면 누르는 중으로 안 봄 (마지막 press 로 80 N 기준이 남던 것)
        pressing = (ts.get("state") == "running" and ts.get("phase") == "press"
                    and time.time() - getattr(self.node, "tamp_time", 0.0) < 2.0)
        if self.changed("tamp_pressing", pressing):
            g.pressing = pressing
            self.log("INFO", f"다짐판 누르기: 힘 정지 기준 {max(g.force_stop, TAMP_PRESS_FORCE_STOP):.0f} N" if pressing else f"힘 정지 기준 {g.force_stop:.0f} N")
        g.poll()
        if g.available and not on:
            self.force_idle()
        self.update_force_live()
        self.publish_monitor()      # 12-14 수정: 아래 처리가 publish_monitor 안(10 Hz, 값 없으면 건너뜀)에 잘못 들어가 있었음
        while g.events:
            kind, info = g.events.pop(0)
            if kind == "trip":
                text = (f"{info['reason']} {info['value']:.1f} {info['unit']} > 정지 {info['limit']:.0f} {info['unit']}")
                self.log("ERROR", f"[사전 정지] {text}" + ("" if info["sent"] else " (정지 서비스 없음!)"))
                self.node.send("guard_stop", msg=text)      # 작업 노드: 하던 일을 멈추고 알람
                self.stop_all("사전 정지", estop=True)        # 12-23 chan (리뷰 5)
                if not (self.node.status and self.node.status.get("state") in (P.RUNNING, P.CALIB)):
                    self.popup("guard", QMessageBox.Warning, "사전 정지",
                               f"<b>사전 정지</b><br>{text}<br><br>두산 충돌 판정 전에 UI 가 로봇을 멈췄습니다."
                               "<br>원인을 확인한 뒤 [재무장]하세요.",
                               [("재무장", self.guard_rearm), ("닫기", None)])
            elif kind == "fault":
                self.log("ERROR", f"[두산 안전 정지] 로봇 상태 {info}")
                self.node.send("robot_fault", msg=f"로봇 상태 {info}")
                self.stop_all("두산 안전 정지", estop=True)   # 12-23 chan (리뷰 5)
                self.popup("fault", QMessageBox.Critical, "두산 안전 정지",
                           f"<b>로봇이 안전 정지했습니다 ({info})</b><br>두산 컨트롤러가 멈춘 상태입니다."
                           "<br>원인(충돌·걸림)을 없앤 뒤 [안전 정지 해제]를 누르세요.",
                           [("안전 정지 해제", self.guard_safe_reset), ("닫기", None)])
            elif kind == "fault_clear":
                self.log("INFO", f"두산 안전 정지 해제됨 → {info}")
                self.close_popup("fault")
                a = (getattr(self, "cur_alarms", None) or {}).get("task")
                if a:
                    self.popup_alarm(a)                      # 이제 재시도/정지 선택 (12-23 chan: 작업 알람만)
            elif kind == "lost":                             # 12-16: 두산 답이 1 s 넘게 없어 다시 요청 (1·10·100·1000번째만)
                self.log("WARN", f"[감시] {info}")
            elif kind == "stop_result":                      # 12-23 chan (리뷰 5): 급정지 요청의 실제 결과
                self.log("INFO" if info else "ERROR", "두산 급정지 요청: " + ("받아들여짐" if info else
                                                                            "실패 또는 서비스 없음! TP 비상정지 확인"))
        ok = g.available and g.connected()
        # 12-15: 실제 노드는 동기 이동이라 늦음↔정상이 몇 초마다 바뀌어 로그가 이 경고로 덮였음(가상 시험 20분에 191번) → 1분에 한 번만
        if self.changed("force_stale", g.force_stale()) and g.force_stale() and time.time() - getattr(self, "_stale_t", 0.0) > 60.0:
            self._stale_t = time.time()
            self.log("WARN", "힘/외력 값이 늦게 들어옵니다 (동기 이동 중?). 이동 중 힘 감시가 안 됩니다 (1분에 한 번만 알림)")
        if not g.available:
            txt, css = "두산 패키지 없음", "color: #7f8c8d;"
        elif not g.enabled:
            txt, css = "감시 꺼짐", "color: #b9770e; font-weight: bold;"
        elif g.is_fault():
            txt, css = f"두산 안전 정지 ({g.state_text()})", "color: white; background: #c0392b; padding: 2px;"
        elif g.tripped:
            txt, css = "사전 정지함 (재무장 필요)", "color: white; background: #e67e22; padding: 2px;"
        elif g.force_stale() or g.torque_stale():
            txt, css = "힘·외력 값 지연·미수신: 이동 중 감시 안 됨", "color: white; background: #d4ac0d; padding: 2px;"
        elif g.available and not g.cli_stop.service_is_ready():
            txt, css = "급정지 서비스 없음: 사전 정지 불가", "color: white; background: #c0392b; padding: 2px;"
        elif ok:
            txt, css = f"감시 중 · {g.state_text()}", "color: #1e8449; font-weight: bold;"
        else:
            txt, css = "로봇 응답 없음", "color: #7f8c8d;"
        self.lbl_guard.setText(txt)
        self.lbl_guard.setStyleSheet(css)
        lines = [f"툴 힘 {g.force:5.1f} N   최대 외력 J{g.torque_joint + 1} {g.torque:5.1f} Nm"
                 if ok and g.force is not None and g.torque is not None else "툴 힘 / 외력: 값 없음"]
        am, vm = g.angle_margin(), g.vel_max()
        if am and vm and self.node.joint_time > time.time() - LINK_TIMEOUT:
            lines.append(f"각도 여유 J{am[0] + 1} {am[1]:5.1f}°   속도 J{vm[0] + 1} {vm[1]:5.1f}/{vm[2]:.0f} °/s")
        else:
            lines.append("관절 각도 / 속도: 값 없음")
        self.lbl_gval.setText("\n".join(lines))
        self.lbl_gval.setStyleSheet("color: #b9770e;" if am and am[1] < 0 else "")
        self.btn_rearm.setEnabled(bool(g.tripped) and self.role == "admin")       # 관리자만 (2026-12-14)
        self.btn_safe_reset.setEnabled(g.is_fault() and self.role in ("operator", "admin"))   # 작업자도 (12-14 변경)

    def publish_monitor(self):
        """DB 기록용 로봇 값 10 Hz (2026-12-14, 성능 지표): 툴 힘(축별·크기·기준값 뺀 값), 관절 외력, 관절 토크 센서, TCP.
        12-31 chan (사용자 "관절도 프레임마다 받으면 되는거잖아"): 관절 각도·속도도 같이 실음 → DB·웹은 100 Hz joint_states 대신
        이 10 Hz 값을 씀 (HMI 가 꺼지면 DB·웹이 스스로 joint_states 를 다시 구독). 힘 값이 없어도 관절이 있으면 보냄."""
        g = self.node.guard
        now = time.time()
        if now - getattr(self, "_t_mon", 0.0) < 0.1:
            return
        gok = g.available and now - g.t_data <= 1.0
        jok = self.node.joint_deg is not None and now - self.node.joint_time < P.MONITOR_JOINT_FRESH
        if not gok and not jok:
            return
        self._t_mon = now
        fresh = gok and g.force_fresh()  # 12-16 (힘로그_2026-12-16): 멈춘 값을 DB 에 계속 쌓지 않음 → 1 s 넘은 힘은 비움(None)
        r3 = lambda v: [round(float(x), 3) for x in v] if v else None      # noqa: E731
        self.node.mon_pub.publish(String(data=json.dumps({
            "force_vec": g.force_vec if fresh else None, "force": g.force if fresh else None,
            "force_rel": getattr(self, "force_rel", None) if fresh else None,
            "ext_torque": g.ext_torque if gok else None, "jts": g.jts if gok else None, "tcp": g.tcp if gok else None,
            "robot_state": g.state if gok else None,
            "joints": r3(self.node.joint_deg) if jok else None, "jvel": r3(self.node.joint_vel) if jok else None})))

    def guard_enable(self, on):
        if not on and self.role != "admin":             # 관리자만 끔 (위젯도 잠기지만 한 번 더 막음)
            self.chk_guard.blockSignals(True); self.chk_guard.setChecked(True); self.chk_guard.blockSignals(False)
            self.require("안전 감시 끄기")
            return
        self.node.guard.enabled = on
        self.log("WARN" if not on else "INFO", "안전 감시 " + ("켬" if on else "끔"))

    def guard_rearm(self):
        if not self.require("재무장"):
            return
        self.node.guard.rearm()
        self.close_popup("guard")
        self.log("INFO", "[사용자] 안전 감시 재무장")

    def guard_safe_reset(self):
        if not self.require("안전 정지 해제", admin=False):     # 작업자도 누를 수 있음 (2026-12-14 팀 결정)
            return
        if self.node.guard.safe_reset():
            self.log("WARN", "[사용자] 두산 안전 정지 해제 요청")
        else:
            self.log("WARN", "안전 정지 해제 불가 (안전 정지 상태가 아니거나 서비스 없음)")

    # ---------------------------------------------------------------- 팝업
    def popup(self, kind, icon, title, text, buttons=(("닫기", None),)):
        """화면을 막지 않는 팝업 (항상 위). buttons = [(글자, 누르면 실행할 함수 또는 None)]"""
        self.close_popup(kind)
        if self.closing:                     # 12-23 chan (리뷰 5): 종료 중엔 새 팝업 안 만듦
            return None
        if isinstance(QApplication.activeModalWidget(), LoginDialog):
            # 12-23 chan (사용자 "과거 노드 발행 이력이 남아서 로그인 창을 가림, X 눌러도 안 닫힘"): HMI 를 켜면 전에 켜 둔
            #   작업·검사 노드의 알람(지난 상태)이 바로 와서, 로그인 창 위에 모달·항상 위 팝업으로 떴음 → 로그인이 끝난 뒤 띄움
            self.pending_popups[kind] = (icon, title, text, buttons)
            return None
        box = QMessageBox(self)
        # 12-23 chan (사용자 "닫기 눌러도 안 닫히는 게 있음"): 시공 계획 창·로그인 창·확인 창처럼 모달 창이 떠 있을 때
        #   뜬 팝업은 Qt 가 입력을 막아서 [닫기]가 안 눌렸음 → 그때는 팝업도 모달로 (가장 나중 모달이 입력을 받음)
        box.setWindowModality(Qt.ApplicationModal if QApplication.activeModalWidget() is not None else Qt.NonModal)
        box.setWindowFlags(box.windowFlags() | Qt.WindowStaysOnTopHint)
        box.setIcon(icon)
        box.setWindowTitle(title)
        box.setText(text)
        box.setFont(QFont(FONT, 12))
        box.setStyleSheet("QPushButton { min-width: 110px; min-height: 36px; font-weight: bold; }")
        actions = {}
        for label, fn in buttons:
            b = box.addButton(label, QMessageBox.AcceptRole)
            b.setObjectName(f"pop_{kind}_{label}")
            actions[b] = fn
            if fn is None:
                # 12-14: 그냥 닫는 버튼이 있으면 창의 X·Esc 로도 닫히게 (없으면 QMessageBox 가 X 를 무시해서
                # "시공 완료" 창이 안 닫혔음). 고르기 전에는 진행 안 하는 알람 팝업(닫는 버튼 없음)은 그대로
                box.setEscapeButton(b)
        if box.escapeButton() is None:
            # 12-23 chan (사용자 "그냥 X 누르면 닫히게"): 닫는 버튼이 없는 팝업도 X·Esc 로 닫힘 (아무 동작 안 함).
            #   알람은 메인 화면 알람 칸에 남아서 거기서 고를 수 있음
            esc = box.addButton("닫기", QMessageBox.RejectRole)
            esc.setObjectName(f"pop_{kind}_esc")
            actions[esc] = None
            box.setEscapeButton(esc)
        box.buttonClicked.connect(lambda b: actions.get(b) and actions[b]())
        def _done(_):
            if self.popups.get(kind) is box:
                self.popups.pop(kind)
            box.deleteLater()                # 12-23 chan (리뷰 21): 닫힌 팝업 객체가 쌓이지 않게
        box.finished.connect(_done)
        self.popups[kind] = box
        box.show()
        return box

    def close_popup(self, kind):
        # QMessageBox 는 Esc 버튼이 없으면 close() 를 무시해서 창이 쌓였다 (2026-12-13 수정) → done() 으로 닫는다
        self.pending_popups.pop(kind, None)
        box = self.popups.pop(kind, None)
        if box:
            box.done(0)
            box.deleteLater()

    def popup_alarm(self, alarm, kind=None):
        kind = kind or ("alarm_insp" if alarm.get("source") == "inspect" else "alarm")
        if alarm["code"] == "INSPECT_CHECK":
            return              # 고장이 아니라 확인. 가운데 창이 AR 을 가리므로 위쪽 칸의 버튼으로만
        if alarm["code"] == "ROBOT_FAULT" and self.node.guard.is_fault():
            return              # 먼저 [안전 정지 해제] 팝업. 해제되면 이 알람 팝업을 띄운다
        if alarm["code"] in ("ROBOT_FAULT", "ROBOT_LINK") and any(
                k in self.popups or k in self.pending_popups for k in ("dsr_error", "dsr_link", "fault", "guard")):
            return              # 12-23 chan: 같은 사건(두산 오류·끊김·안전 정지)을 HMI 가 이미 팝업으로 띄움 → 두 번 안 띄움 (알람 칸엔 남음)
        if alarm["code"] == "E-STOP":
            self.popup(kind, QMessageBox.Critical, "비상정지",
                       f"<b>비상정지</b><br>{alarm['msg']}",
                       [("비상정지 해제", lambda: self.cmd("reset", "WARN", "비상정지 해제")), ("닫기", None)])
            return
        btns = [(P.ACTIONS.get(n, n), (lambda n=n: self.answer(alarm, n))) for n in alarm.get("actions", [])]
        # 12-23 chan (사용자 "에러 팝업 안 닫히게 해놓냐"): 선택 버튼만 있으면 X·Esc 로도 안 닫혔음 → [닫기] 추가.
        #   팝업만 닫히고 알람은 그대로 (메인 화면 알람 칸에 같은 선택 버튼이 남고, 고를 때까지 로봇은 다음 동작 안 함)
        self.popup(kind, QMessageBox.Critical, f"알람 {alarm['code']}",
                   f"<b>{alarm_title(alarm)}</b><br>{alarm['msg']}<br><br>처리 방법을 선택하세요. "
                   "고를 때까지 다음 동작은 하지 않습니다.<br>(닫아도 화면 위 알람 칸에서 고를 수 있음)",
                   (btns or [("작업 정지", lambda: self.cmd("stop", "WARN", f"알람 {alarm['code']}: 작업 정지"))])
                   + [("닫기", None)])

    def popup_done(self, s):
        dz = [abs(d) for d in s["inspect"]["dz"] if d is not None]
        judge = s["inspect"]["judge"]
        cnt = {k: sum(1 for j in judge if j == k) for k in P.JUDGE_TEXT}
        text = (f"<b>시공 완료</b><br><br>설치 {s['ok']}개 · 건너뜀 {s['skip']}개 · 실패 시도 {s['fail']}회<br>"
                f"단차: 합격 {cnt[P.J_PASS]} · 통과(작업자) {cnt[P.J_ACCEPT]} · 측정 실패 {cnt[P.J_MEAS_FAIL]}"
                f" · 미설치 {cnt[P.J_NOT_INST]}"
                + (f"<br>기준면에서 최대 {max(dz):.2f} mm" if dz else "")
                + "<br><br>로봇은 인도 위에 그대로 있습니다. 닫으면 ④ 탭에서 2D·3D·AR 로 단차를 볼 수 있습니다"
                + "<br>결과는 웹 대시보드에서 CSV 로 받을 수 있습니다")
        bad = self.problem_cells() if hasattr(self, "lbl_problem") else {}
        btns = [("④ 단차 결과 보기", lambda: self.tabs.setCurrentIndex(3))]
        redo = (bad.get("불합격") or []) + (bad.get("측정 실패") or [])
        if redo:                                       # 12-30 사용자 "다 하고 한번만": 따로 뜨던 '다시 볼 칸' 창 내용을 여기에
            text += (f"<br><br><b>다시 볼 칸: {', '.join(f'{no}번' for no, _ in redo)}</b>"
                     f" (불합격 {len(bad.get('불합격') or [])} · 측정 실패 {len(bad.get('측정 실패') or [])})")
            if any(self.reinsp_left(no) > 0 for no, _ in redo):
                btns.append(("불합격·실패 칸 재검사", lambda: self.request_reinspect(None)))
            btns.append(("부분 보수 (로봇)", lambda: self.ask_repair(None)))
        self.close_popup("reinsp")                     # 먼저 떠 있던 '다시 볼 칸' 창이 있으면 닫고 이 창 하나만
        self.tabs.setCurrentIndex(3)                   # 12-29 사용자 "팝업 닫고 거기서 단차 결과 2D 3D AR 로": 닫으면 바로 ④ 결과
        self.popup("done", QMessageBox.Information, "시공 완료", text, btns + [("닫기", None)])   # 12-23 chan: 확인만 있던 것

    def update_buttons(self, s):
        state = s["state"] if s else None
        ready = bool(s and s["plan"] and s["calib"])
        idle_like = state in (P.IDLE, P.READY, P.STOPPED, P.DONE)
        en = {
            self.btn_plan: idle_like,
            self.btn_start: state in (P.READY, P.STOPPED) and ready,
            self.btn_pause: state == P.RUNNING,
            self.btn_resume: state == P.PAUSED or (state == P.STOPPED and ready and bool(s.get("resume"))),   # 12-23 chan
            # 12-23 chan (리뷰 19): [정지]는 언제나 (통신 끊김·실제 이동 중에도). 권한도 필요 없음
            self.btn_stop: True,
            self.btn_reset: state == P.ESTOP,
            self.btn_home: state in P.MANUAL_STATES,
            self.btn_joint: state in P.MANUAL_STATES,
            self.btn_gopen: state in P.MANUAL_STATES,
            self.btn_gclose: state in P.MANUAL_STATES,
            # 12-23 chan: 공정 하나만 실행 (② ③). 계획이 있고 대기·정지·완료일 때
            # 12-28 chan (사용자 "최초에 켤 때 공정 하나만 실행 부분 구현된 것들은 버튼 활성화 다시 해놔"): 작업 노드가 있고 수동 가능 상태
            #   (처음 켠 IDLE 포함)면 켬. 계획이 없으면 누를 때 run_stage 가 "시공 계획을 먼저 적용하세요" 로 알려 줌. ② 는 CAPS 로 계속 끔
            # 12-30 chan (2차 점검 40): 완료(DONE)에서는 작업 노드가 '계획을 다시 적용' 만 안내하고 실행 안 함 → 버튼도 끔
            self.btn_run_flat: bool(s) and state in P.MANUAL_STATES and state != P.DONE and not s.get("manual"),
            self.btn_run_place: bool(s) and state in P.MANUAL_STATES and state != P.DONE and not s.get("manual"),
            # ④: 검사 노드(작업 노드 depth_inspect)가 있으면. 작업 노드 상태가 아직 없어도 (예전처럼)
            self.btn_insp: self.inspect_alive() and (self.node.insp_meas or {}).get("state") not in ("measuring", "deciding")
                           and (s is None or state in P.MANUAL_STATES),
            self.btn_stock: ((self.stock_alive() and (self.node.stock_meas or {}).get("state") != "measuring")
                             or (not self.stock_alive() and s is not None))
                            and (s is None or state in P.MANUAL_STATES),
            self.sl_speed: bool(s) and state != P.ESTOP,
        }
        if s and s.get("config_error"):                  # E13: 계획·보정·시작 잠금
            for b in (self.btn_plan, self.btn_start):
                en[b] = False
        # 12-23 chan (리뷰 1): 로봇을 움직이는 버튼은 공통 잠금(검사·재고·수동·계획 답 대기·안전 상태)으로 한 번 더
        lock = {k: self.interlock(k)[0] for k in ("task", "manual", "gripper", "inspect", "stock")}
        for b in (self.btn_start, self.btn_run_flat, self.btn_run_place):
            en[b] = en[b] and lock["task"]
        en[self.btn_plan] = en[self.btn_plan] and not self.insp_busy() and not self.stock_busy() and not self.plan_wait
        for b in (self.btn_home, self.btn_joint):
            en[b] = en[b] and lock["manual"]
        for b in (self.btn_gopen, self.btn_gclose):         # 12-31 chan: 두산 안전 정지 중에도 그리퍼는 됨
            en[b] = en[b] and lock["gripper"]
        en[self.btn_insp] = en[self.btn_insp] and lock["inspect"]
        en[self.btn_stock] = en[self.btn_stock] and lock["stock"]
        # 12-23 chan (리뷰 7): 작업 노드에 아직 없는 기능은 임시로 끔
        en[self.btn_joint] = en[self.btn_joint] and P.CAPS["move_joint"]
        en[self.btn_run_flat] = en[self.btn_run_flat] and P.CAPS["run_flat"]
        steps = ((s or {}).get("plan") or {}).get("steps") or [True] * 4
        if (steps[1] and not P.CAPS["flat_in_start"]) or (steps[3] and not P.CAPS["inspect_in_start"]):
            en[self.btn_start] = False
        # 로그인 권한 (2026-12-14): 운전 버튼은 작업자 이상, 계획·수동은 관리자. 정지는 항상
        op, adm = self.role in ("operator", "admin"), self.role == "admin"
        for b in (self.btn_start, self.btn_pause, self.btn_resume, self.btn_reset):
            en[b] = en[b] and op
        for b in (self.btn_plan, self.btn_home, self.btn_gopen, self.btn_gclose, self.btn_insp, self.btn_stock,
                  self.btn_run_flat, self.btn_run_place,
                  self.sl_speed, self.btn_joint):
            en[b] = en[b] and adm
        en[self.btn_reinsp_fail] = en[self.btn_insp]         # 12-23 chan (H-3): 재검사도 [단차 검사]와 같은 조건
        en[self.btn_reinsp_sel] = en[self.btn_insp]
        for b, e in en.items():
            b.setEnabled(bool(e))
        for b, base in ((self.btn_run_flat, "적용한 계획대로 바닥 평탄화 + 다지기만 합니다 (계획 적용 뒤, 대기·정지 상태)"),
                        (self.btn_run_place, "적용한 계획의 패턴대로 블록 설치만 합니다 (계획 적용 뒤, 대기·정지 상태)")):
            b.setToolTip("완료 상태: 다시 하려면 [시공 계획]을 다시 적용하세요" if state == P.DONE else base)
        if not s:
            hint = "작업 노드를 기다리는 중"
        elif s.get("config_error"):
            hint = "[E13] 설정 파일 오류: 파일을 고친 뒤 작업 노드를 다시 실행하세요"
        elif not s["plan"]:
            hint = "① 시공 계획을 적용하세요"
        else:
            hint = P.STATE_HINT.get(state, "")
            rp = s.get("resume")
            if state == P.STOPPED and rp:
                hint += f"\n→ 이어서: {P.STAGES[rp['stage']]}" + (f" {rp['cell']}번 칸부터" if rp.get("cell") else "")
        self.lbl_hint.setText(hint)

    def find_action_button(self, name):
        return self.findChild(QPushButton, f"act_{name}")


_NEVER = lambda: False      # noqa: E731  wait_for_ready_callbacks 는 인자가 같아야 대기 목록을 다시 씀 (매번 새 lambda 면 매번 새로 만듦)


def spin_ready(exe):
    """12-31 chan: 준비된 콜백을 하나 실행하면 True, 할 일이 없으면 False (spin_once(0) 과 같게 + 할 일 유무).
    콜백 안 예외는 spin_once 처럼 다시 던짐. rclpy 안쪽 함수가 없으면(버전이 바뀜) spin_once 로 돌리고 True."""
    from rclpy import executors as X
    if not all(hasattr(exe, a) for a in ("_enter_spin", "_exit_spin", "wait_for_ready_callbacks")):
        exe.spin_once(timeout_sec=0.0)
        return True
    idle = tuple(getattr(X, n) for n in ("TimeoutException", "ShutdownException", "ConditionReachedException") if hasattr(X, n))
    exe._enter_spin()
    try:
        for attempt in range(2):
            # rclpy 는 대기 0 s 면 콜백을 하나 내준 바로 뒤에도 시간 초과를 던짐 (남은 메시지가 있어도) →
            #   한 번은 새 대기 목록으로 다시 봐서 그래도 없을 때만 "할 일 없음" (테스트 test_each_message_once)
            try:
                handler, _, _ = exe.wait_for_ready_callbacks(0.0, None, _NEVER)
                break
            except idle:
                if attempt:
                    return False
        handler()
        if handler.exception() is not None:
            raise handler.exception()
        handler.result()
        return True
    finally:
        exe._exit_spin()


def main(args=None):
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)   # 12-23 chan: 신호는 HMI 종료 경로가 받음
    node = HmiNode()
    app = QApplication(sys.argv)
    win = MainWindow(node)
    # 12-23 chan (리뷰 5): Ctrl+C·종료 신호도 창 닫기와 같은 종료 경로 (로봇 정지 후 끝). 전엔 바로 quit
    # 12-24 chan: 신호는 ROS 처리(drain 의 spin_once) 도중에 올 수 있음 → 거기서 바로 shutdown(안에서 다시 spin) 하면
    #   "Executor is already spinning" 으로 창이 안 꺼졌음 (가상 실행에서 확인). Qt 이벤트로 미뤄서 drain 이 끝난 뒤 실행
    signal.signal(signal.SIGINT, lambda *_: QTimer.singleShot(0, lambda: win.shutdown("Ctrl+C")))
    signal.signal(signal.SIGTERM, lambda *_: QTimer.singleShot(0, lambda: win.shutdown("종료 신호")))
    win.show()                                              # 12-23 chan: 일반 창으로 시작, 최대화·F11 전체화면 가능
    win.apply_role()                                        # 로그인 전: 비상정지·정지만
    app.installEventFilter(win)                             # 12-29 chan: 자동 로그아웃용 입력 감지
    QTimer.singleShot(300, win.login_dialog)                # 켜자마자 로그인 창 (취소하면 보기만)

    # 12-23 chan (사용자 "왜 자꾸 작업노드가 뒤졌다고 뜸?"): 예전엔 10 ms 마다 spin_once 한 번 = 콜백 하나만 처리.
    #   joint_states 만 100 Hz 라 CPU 가 바빠 타이머가 늦으면 받은 메시지가 밀려서, 작업 노드는 0.1 s 마다 상태를 보내는데도
    #   /paving/status 처리가 1 s(LINK_TIMEOUT) 넘게 늦어 "작업 노드와 연결이 끊겼습니다"가 1~3 s 마다 떴음 (가상, load 24).
    #   → 틱마다 최대 50개 또는 30 ms 까지 처리
    exe = rclpy.executors.SingleThreadedExecutor()
    exe.add_node(node)
    node.exe = exe

    def drain():
        if not rclpy.ok():                      # 12-23 chan: ROS 가 먼저 꺼지면(신호) 창도 끝냄 → launch 가 나머지 노드를 끔
            app.quit()
            return
        # 12-23 chan (리뷰 20): 10 ms 마다 30 ms 까지 잡던 것 → 20 ms 마다 최대 8 ms (나머지는 화면·버튼에)
        # 12-31 chan (CPU 측정): 예전엔 처리할 게 없어도 40번 / 8 ms 를 다 돌았음. rclpy 는 할 일이 떨어질 때마다
        #   대기 목록을 새로 만들어서 그게 HMI CPU 의 절반 → 할 일이 없으면 이 틱은 끝 (밀렸을 땐 예전처럼 최대 40개·8 ms)
        t_end = time.monotonic() + 0.008
        for _ in range(40):
            if not spin_ready(exe):
                break
            if time.monotonic() > t_end:
                break

    spin = QTimer()
    spin.timeout.connect(drain)
    spin.start(20)

    code = app.exec_()
    spin.stop()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
