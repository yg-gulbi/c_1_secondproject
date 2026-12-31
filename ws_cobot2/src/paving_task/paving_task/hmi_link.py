#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
1차 hmi_link.py 를 복사해 2차 HMI 계획(인도별 패턴 1·3, 공정 켜기/끄기, 공정 하나만 실행)을 받게 한 것 (2026-12-23 jhk).

로봇 작업 스크립트 <-> 제어 HMI(paving_hmi) 연결.

paving_hmi/protocol.py 약속을 따른다 (std_msgs/String 에 JSON):
  /paving/status  작업 -> HMI, 10 Hz  (상태, 단계, 적재대, 칸 진행, 힘, 알람)
  /paving/cmd     HMI -> 작업        (start / pause / resume / stop / estop / guard_stop ...)

DSR_ROBOT2 노드와 섞이지 않게 **별도 노드를 별도 스레드**에서 돌린다.
  - 로봇 동작(DSR 함수)은 여기서 부르지 않는다. 예외: 비상정지 때 move_stop 서비스만 이 노드의 클라이언트로 부름
  - 작업 스크립트는 checkpoint() 를 동작 사이마다 불러서 일시정지/정지를 따른다

1단계 범위 (2026-12-12)
  - 계획·기준 측정은 고정값으로 미리 채움 -> HMI 에서 바로 [시작] 가능
  - 공정: ① 적재대 확인(실제 측정) -> ② 평탄화(아직 없음, 건너뜀) -> ③ 블록 설치(실제) -> ④ 단차 검사(아직 없음, 건너뜀)
  - 일시정지/재개: 다음 동작 전에 멈춤 / 정지: 다음 동작 전에 작업 끝냄
  - 비상정지·UI 안전 감시 정지·두산 오류: move_stop + 작업 끝냄
  - 이어서 하기 (F14 1단계): 정지/알람 뒤에도 노드가 살아 있고, [시작]을 다시 누르면 끝난 칸은 건너뛰고 이어서 함
    (노드를 껐다 켜면 처음부터. 파일 저장은 2단계)
  - HMI 연결 신호(heartbeat, E14), 알람 선택(재시도/건너뛰기)은 아직 안 받음

2단계 (2026-12-13, 통합)
  - ② 평탄화: run_flat() 이 평탄화 노드(paving_flatten flatten_serve, 영광 v2)에 인도 전체를 요청하고 끝날 때까지 기다림 (12-29)
      /paving/flat_request {"req_id", "kind": "fix", "area": "lower"|"upper"|"both"} → /paving/flat_result {"req_id", "state", "pass", ...}
      정지는 같은 토픽에 {"req_id", "kind": "stop"}. 일시정지는 v2 에 없어서 평탄화 중에는 받지 않음. flat_mode 는 안 씀
      12-29 chan (사용자 "고속 정밀 날리고 평탄화 횟수 제한만"): 계획의 passes(1~50)를 인도 하나의 쓸기 한도로 요청에 "last" 로 넣음
      다지기 (12-16 chan, 사용자 "슥삭하고 그다음에 탕탕"): 긁기가 끝나면 run_tamp() 가 다짐판 노드
      (paving_inspect tamp_flat wait_request:=true)에 맡김. /paving/tamp_request {"id", "areas"} → /paving/tamp_status,
      정지·일시정지는 /paving/tamp_cmd. 고속·정밀 모두 무조건 (사용자 "다지기 그냥 평탄화에 무조건 포함"). 상태는 HMI st["flat"]["tamp"] 에 옮겨 담음
  - ④ 단차 검사: run_inspect() 가 검사 노드(paving_inspect)에 요청하고 끝날 때까지 기다림
      /paving/inspect_request {"tol"} → /paving/inspect_result 를 HMI 상태 inspect 에 옮겨 담음.
      작업자 선택(ask)은 HMI 가 검사 노드와 직접 주고받음. 정지면 {"cancel": true} 와 ask 에 "stop" 을 보냄
      12-28: 그 노드 대신 이 노드가 직접 잴 수 있음 (inspect_here). HMI [④ 단차 검사] 요청을 받아 수동 조작처럼 실행하고
      결과를 같은 주제로 보냄. 다른 검사 노드가 켜져 있으면 요청도 발행도 하지 않음 (둘이 로봇을 같이 움직이지 않게)
  - 설치 결과: 칸을 끝낼 때마다 /paving/install_result {"cell_id": 설치번호, "status": "PLACED"} (검사 노드가 받음)
  - 계획: 줄·칸은 티칭한 고정 배치. 평탄화 횟수·평탄화 힘·단차 허용만 받아서 씀
  - 수동 조작 (대기·정지·완료 상태): 홈 / 그리퍼 열기·닫기 / 재고 측정 → 작업 스크립트가 serve_controls() 로 실행
  - 12-13: ask(code, msg, actions) 로 작업을 멈추고 HMI 에서 고르게 함 (적재대 부족: 있는 만큼 진행 / 보충 후 재측정 / 정지)
  - 속도: set_speed 를 받아 두었다가 다음 checkpoint 에서 작업 스크립트가 change_operation_speed 로 적용
"""
import json
import os
import threading
import time
from collections import deque

from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from paving_task import cells as CL
from paving_task import plan as PL

CMD_TOPIC = "/paving/cmd"
STATUS_TOPIC = "/paving/status"
INSTALL_TOPIC = "/paving/install_result"     # 작업 -> 검사 노드
FLAT_REQ_TOPIC = "/paving/flat_request"      # 작업 -> 평탄화 노드
FLAT_RESULT_TOPIC = "/paving/flat_result"    # 평탄화 노드 -> 작업 (transient_local)
FLAT_MAX = 50                                 # 12-29 chan: 계획의 평탄화 횟수(= v2 쓸기 한도 last) 범위 1~50 (paving_flatten repair.MAX_LAST)
FLAT_LAST = 10                                # v2 가 인도 하나에서 쓰는 횟수의 상한 (paving_flatten repair.LAST), 진행 표시용
FLAT_STOP_WAIT = 120.0                        # 정지를 보낸 뒤 답을 기다리는 시간 [s]. v2 는 쓸 길을 계산하는 동안(약 40 s)에는 정지를 늦게 봄
TAMP_REQ_TOPIC = "/paving/tamp_request"      # 작업 -> 다짐판 노드 (12-16 chan)
TAMP_CMD_TOPIC = "/paving/tamp_cmd"
TAMP_STATUS_TOPIC = "/paving/tamp_status"    # 다짐판 노드 -> 작업 (transient_local)
TAMP_SILENT = 30.0                            # 다지기 중 무소식 허용 [s] (누르기 2 s × 2번 + 재기 이동 중에도 0.5 s 마다 보냄)
INSPECT_REQ_TOPIC = "/paving/inspect_request"
INSPECT_TOPIC = "/paving/inspect_result"     # 검사 노드 -> 작업·HMI (transient_local)
INSPECT_DECISION_TOPIC = "/paving/inspect_decision"
HEARTBEAT_TIMEOUT = 3.0                       # HMI 신호가 이만큼 끊기면 일시정지 [s]
PATCH_OK = 2.5                                   # v2 메꾸기의 합격 기준 [mm] (12-30 사용자: 2.0 보다 널널하게). 우리 검사 level.OFF_MAX 와 같음
PATCH_DIG, PATCH_EVERY = 2.2, 2                # 포설 중 메꾸기: 처음 파임 [mm] (작을수록 날이 더 내려감, v2 기본 2.4), 이만큼 쓸 때마다 찍음 (기본 5).
#   12-30 18:20 실제: 2.4 로 시작해 10번 쓸어도 2.77 → 2.62 mm. 찍을 때마다 1.8 이 가장 잘 맞았음
LINK_WAIT = 5.0                               # 요청 뒤 이 시간 안에 응답이 없으면 그 노드 없음 [s]
INSPECT_SILENT = 60.0                         # 검사 중 무소식 허용 [s] (12-13: 5 s 였는데 접촉 측정 이동 중에는 검사 노드가
                                              #  상태를 못 보내 10 s 가까이 조용해서 '끊김'으로 잘못 멈췄다)

# 상태 / 단계 / 칸 상태 (paving_hmi/protocol.py 와 같은 값)
IDLE, READY, RUNNING, PAUSED, ALARM, STOPPED, DONE, ESTOP = (
    "IDLE", "READY", "RUNNING", "PAUSED", "ALARM", "STOPPED", "DONE", "ESTOP")
S_WAIT, S_DOING, S_DONE, S_ALARM = 0, 1, 2, 3
CELL_WAIT, CELL_DOING, CELL_DONE, CELL_FAIL, CELL_SKIP = 0, 1, 2, 3, 4
J_NONE = 0
FORCE_WARN_RATIO = 0.7


AREAS = ("upper", "lower", "both")           # 설치 구역 (protocol.AREAS). 위쪽 인도 = 1구역, 아래쪽 = Y -272.71mm
AREA_KO = {"upper": "위쪽 인도", "lower": "아래쪽 인도", "both": "양쪽 인도"}


def area_list(area):
    """계획의 인도 목록 (protocol.plan_areas). 양쪽이면 위쪽 인도부터."""
    return ["upper", "lower"] if area == "both" else [area]


def install_order(rows, cols, n_areas=1):
    """HMI 의 칸 번호 순서 (protocol.install_order). n번째로 놓는 블록 -> HMI 칸 인덱스."""
    order = []
    for a in range(n_areas):                   # 인도마다 (위쪽 먼저)
        base = a * rows * cols
        for r in range(rows):                  # 먼 줄부터, 줄마다 오른쪽 → 왼쪽: 3 2 1 / 6 5 4 / 9 8 7
            order += [base + r * cols + c for c in range(cols - 1, -1, -1)]
    return order


def flat_unmeasured(areas):
    """v2 설정에서 자리를 아직 재지 않은(추정값) 인도들."""
    from ament_index_python.packages import get_package_share_directory
    with open(os.path.join(get_package_share_directory("paving_flatten"), "config", "areas.json"), encoding="utf-8") as f:
        known = json.load(f)
    return [a for a in areas if not known.get(a, {}).get("measured")]


class StopJob(Exception):
    """HMI 에서 정지/비상정지/안전 정지가 와서 작업을 끝냄."""


class HmiLink:
    flat_only = False                            # HMI [② 바닥 평탄화만] 으로 시작했는지
    flat_last = FLAT_LAST                        # 12-29 chan: 이번 평탄화 요청의 인도 하나 쓸기 한도
    flat_busy = False                            # v2 평탄화 노드가 로봇을 움직이는 중 (일시정지를 못 받음)
    insp, insp_cancel = None, False             # 이 노드가 직접 재는 ④ (InspectState), 취소 요청
    manual_busy = manual_paused = pause_cli = resume_cli = None     # 12-30 chan: __init__ 없이 만든 시험용 객체에도 있게

    def __init__(self, robot_id, n_cells, rows, cols, stock_rows, stock_cols, max_stack,
                 calib, wait_start, logger, area="upper", inspect_here=False):
        import rclpy
        self.log = logger
        self.lock = threading.Lock()
        self.node = rclpy.create_node("paving_task_hmi_link")      # DSR 노드와 다른 노드
        self.pub = self.node.create_publisher(String, STATUS_TOPIC, 10)
        self.node.create_subscription(String, CMD_TOPIC, self.on_cmd, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.install_pub = self.node.create_publisher(String, INSTALL_TOPIC, 10)
        self.flat_req_pub = self.node.create_publisher(String, FLAT_REQ_TOPIC, 10)
        self.insp_req_pub = self.node.create_publisher(String, INSPECT_REQ_TOPIC, 10)
        self.insp_dec_pub = self.node.create_publisher(String, INSPECT_DECISION_TOPIC, 10)
        self.flat_msgs, self.insp_msg, self.insp_time = deque(maxlen=50), None, 0.0
        self.node.create_subscription(String, FLAT_RESULT_TOPIC, self._on_flat, latched)
        # 12-16 chan: 다짐판 다지기 (② 평탄화 안, 긁기 뒤)
        self.tamp_req_pub = self.node.create_publisher(String, TAMP_REQ_TOPIC, 10)
        self.tamp_cmd_pub = self.node.create_publisher(String, TAMP_CMD_TOPIC, 10)
        self.tamp_msg, self.tamp_time = None, 0.0
        self.node.create_subscription(String, TAMP_STATUS_TOPIC, self._on_tamp, latched)
        self.node.create_subscription(String, INSPECT_TOPIC, self._on_inspect, latched)
        self.controls = []              # 수동 조작 대기열 (작업 스크립트가 serve_controls 에서 실행)
        self.ask_answer = None          # ask() 로 물은 알람의 답 (12-13: 적재대 부족 팝업)
        self.speed_req = None           # 받은 속도 [%], 다음 checkpoint 에서 적용
        self.on_speed = None            # 작업 스크립트가 넣는 함수 (change_operation_speed)
        self.req_id = 0
        self.area_locked = False        # 첫 블록을 놓기 시작하면 설치 구역을 못 바꿈 (12-14)
        # 12-15 chan (사용자 "정지하고 계획 적용하면 다 초기화"): 정지·완료 뒤 [계획 적용] = 처음부터 다시.
        #   can_reset() 은 작업 스크립트가 넣는 함수 (못 하는 이유 문구 또는 None), on_reset() 은 작업 스크립트 쪽 진행 상황 초기화
        #   (wait_start 안, 작업 스레드에서 부름). 블록을 들고 있거나 밀기 중이면 초기화 안 함
        #   정지 명령 직후엔 상태가 STOPPED 여도 작업 스레드가 아직 멈추는 중 → 초기화는 작업 스레드가 wait_start 에 들어온 뒤 (_take_reset)
        self.can_reset, self.on_reset, self.reset_req, self.waiting = None, None, False, False
        # 12-30 사용자 "걸려도 재시도나 정지후에 다시 시작 누르면 되게": 평탄화가 움직이다 멈췄는지 / [재시도] 때 스크래퍼를 받침에 돌려놓는 함수 (작업 스크립트가 넣음)
        self.flat_stuck, self.on_flat_retry = False, None

        # 비상정지용 move_stop (이 노드의 클라이언트, 이 스레드의 executor 가 응답을 받음)
        self.stop_cli = self.pause_cli = self.resume_cli = None
        try:
            from dsr_msgs2.srv import MoveStop
            self.MoveStop = MoveStop
            self.stop_cli = self.node.create_client(MoveStop, f"/{robot_id}/dsr_controller2/motion/move_stop")
        except ImportError:
            self.log.warn("[HMI] dsr_msgs2 없음 -> 비상정지 때 move_stop 을 못 부름")
        # 12-30 chan (사용자 "수동일때 … 전부 막아 자동때처럼", "일시정지지? 비상정지가 아니라?"): 수동 이동(관절·직교·홈) 도중 CCTV 침입 →
        #   그 자리에서 move_pause, [재개] → move_resume (이동은 끝나지 않고 기다림, 상태는 PAUSED)
        try:
            from dsr_msgs2.srv import MovePause, MoveResume
            self.MovePause, self.MoveResume = MovePause, MoveResume
            self.pause_cli = self.node.create_client(MovePause, f"/{robot_id}/dsr_controller2/motion/move_pause")
            self.resume_cli = self.node.create_client(MoveResume, f"/{robot_id}/dsr_controller2/motion/move_resume")
        except ImportError:
            pass
        self.manual_busy = None          # 하는 중인 수동 조작 글자 (serve_controls)
        self.manual_paused = None        # CCTV 로 멈춘 수동 이동: 멈추기 전 상태

        self.order = install_order(rows, cols)
        self.cells_per_area = rows * cols
        n_slot = stock_rows * stock_cols
        self.plan = {"area": "upper", "rows": rows, "cols": cols, "pattern": "grid",
                     "passes": 4, "flat_force": 20.0, "tol": 1.5,      # 평탄화 4회(1방향=1회), 단차 ±1.5 (ycs 기본)
                     "flat_mode": "fast"}                              # 평탄화 모드 fast | precise (12-15)
        self.area_codes, self.steps, self.hb = None, [True] * 4, None  # 인도별 패턴 코드 (계획을 받기 전에는 None), 공정 켜짐, HMI 신호 시각
        self.st = {
            "state": IDLE if wait_start else RUNNING, "stage": -1, "stage_st": [S_WAIT] * 4,
            "action": "시공 계획을 적용하세요" if wait_start else "시작",
            "calib": calib, "plan": None, "plan_result": None,
            "stock": {"rows": stock_rows, "cols": stock_cols, "heights": [None] * n_slot,
                      "counts": [None] * n_slot, "current": -1, "need": n_cells,
                      "measured": [False] * n_slot, "failed": [False] * n_slot, "measuring": False,
                      "max_stack": max_stack, "next": None},
            "flat": {"pass_done": 0, "passes": self.plan["passes"], "progress": 0.0, "tool": "보관",
                     "mode": "fast", "phase": None, "step": None, "steps": None,
                     "before_sd": None, "predict_sd": None, "after_sd": None, "tamp": None},
            "place": {"cells": [CELL_WAIT] * (rows * cols), "current": -1, "phase": ""},
            "inspect": {"dz": [None] * (rows * cols), "judge": [J_NONE] * (rows * cols), "current": -1},
            "force": 0.0, "force_limit": 0.0, "force_warn": 0.0, "height": 0.0,
            "alarm": None, "ok": 0, "fail": 0, "skip": 0, "robot_state": "STANDBY",
            "speed_pct": 100.0, "gripper_closed": False, "resume": None, "config_error": None,
        }
        self._set_area(area)
        self.started = threading.Event()
        if not wait_start:
            self.started.set()
        self.stop_reason = None         # None 이면 계속, 문구가 있으면 다음 checkpoint 에서 StopJob
        self.alarm_id = 0

        if inspect_here:
            from paving_inspect.hmi_state import InspectState
            self.insp = InspectState(rows, cols)
            self.insp.s["area"] = area
            self.insp_pub = self.node.create_publisher(String, INSPECT_TOPIC, latched)
            self.node.create_subscription(String, INSPECT_REQ_TOPIC, self._on_inspect_req, 10)
            self.node.create_subscription(String, INSPECT_DECISION_TOPIC, self._on_inspect_decision, 10)
            self.node.create_timer(1.0, self._pub_inspect)
        self.node.create_timer(0.1, self.publish)
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()
        self.log.info(f"[HMI] 연결 시작: {STATUS_TOPIC} 발행, {CMD_TOPIC} 수신"
                      + (" / HMI [시작]을 누르면 작업 시작" if wait_start else " / 바로 작업 시작"))

    def _spin(self):
        try:
            self.exe.spin()
        except Exception as e:          # 종료 중 예외는 무시
            self.log.debug(f"[HMI] spin 끝: {e}")

    def _pub(self, pub, d):
        pub.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def _on_tamp(self, msg):
        try:
            self.tamp_msg = json.loads(msg.data)
            self.tamp_time = time.monotonic()
        except json.JSONDecodeError:
            pass

    def _on_flat(self, msg):
        try:
            self.flat_msgs.append(json.loads(msg.data))
        except json.JSONDecodeError:
            pass

    def _on_inspect(self, msg):
        try:
            self.insp_msg = json.loads(msg.data)
            self.insp_time = time.monotonic()
        except json.JSONDecodeError:
            pass

    # ------------------------------------------------------------------ ④ 단차 검사를 이 노드가 직접 (12-28)
    def _other_inspector(self):
        return self.node.count_publishers(INSPECT_TOPIC) > 1

    def _pub_inspect(self):
        if self.insp and not self._other_inspector():
            with self.lock:
                d = dict(self.insp.s)
            self._pub(self.insp_pub, d)

    def inspect_busy(self):
        return bool(self.insp) and self.insp.s["state"] in ("measuring", "deciding")

    def _on_inspect_req(self, msg):
        """HMI [④ 단차 검사] → 수동 조작 대기열. {"cancel": true} 면 로봇을 멈추고 끝냄."""
        try:
            d = json.loads(msg.data or "{}")
        except json.JSONDecodeError:
            return
        if not isinstance(d, dict) or self._other_inspector():
            return
        if d.get("cancel"):
            with self.lock:
                busy = self.inspect_busy()
                queued = [c for c in self.controls if isinstance(c, tuple) and c[0] == "inspect"]
                for c in queued:
                    self.controls.remove(c)
                self.insp_cancel = busy and not queued
            if queued:
                self.inspect_done("취소됨")
            elif busy:
                self._call_move_stop()
            return
        with self.lock:
            if self.inspect_busy():
                return
            area = d.get("area") or "upper"
            code = (self.area_codes or {}).get(area)
            tol, off = d.get("tol"), d.get("no_offset")
            tol = float(tol) if isinstance(tol, (int, float)) and 0 < tol <= 5 else float(self.plan["tol"])
            off = off if isinstance(off, int) and off >= 0 else 0
            why = ("작업 노드가 일하는 중" if self.st["state"] not in (READY, STOPPED, DONE, IDLE) or self.started.is_set() else
                   "이 인도의 시공 계획을 먼저 적용하세요" if not code else None)
            if why:
                # 12-30 chan (2차 점검 16): 거절이면 start() 를 안 부름 (예전엔 이전 검사 결과를 비운 뒤 실패로 끝냄).
                #   단차·판정·구역은 그대로 두고 새 번호 + 거절 표시만 → HMI 는 재검사 횟수를 안 셈
                self.insp.s.update(state="done", current=-1, ask=None, csv=None, error=True, refused=True,
                                   seq=max(self.insp.s["seq"] + 1, int(time.time())), req_area=area,
                                   msg=f"단차 검사 안 함: {why} (이전 결과는 그대로)")
            else:
                # 고른 칸만 (cells) 요청해도 전체를 잼: 단차는 이웃 칸과의 차이이고, 한 번 찍으면 모두 나옴
                self.insp.start(range(1, self.cells_per_area + 1), tol, off)
                self.insp.s.update(area=area, near=[False] * self.cells_per_area, refused=False, req_area=area,
                                   seq=max(self.insp.s["seq"], int(time.time())))      # 노드를 다시 켜도 지난 번호와 안 겹치게
                self.insp_cancel = False
                self.controls.append(("inspect", area, code, tol, off))
        self.log.info(f"[HMI] 단차 검사 요청: {AREA_KO.get(area, area)} (허용 {tol:.1f} mm)" + (f" -> 안 함: {why}" if why else ""))
        self._pub_inspect()

    def inspect_placed(self, off):
        """이 인도에서 놓은 것으로 아는 칸 번호 (1부터)."""
        with self.lock:
            c = self.st["place"]["cells"]
            return {k + 1 for k in range(self.cells_per_area) if off + k < len(self.order) and c[self.order[off + k]] == CELL_DONE}

    def inspect_at(self, n):
        """지금 재는 칸 (1부터) 을 HMI 에 보임."""
        with self.lock:
            self.insp.measuring(n)
        self._pub_inspect()

    def inspect_result(self, out, off):
        """잰 값을 HMI 에 보임. 로봇이 홈에 돌아갈 때까지는 아직 '측정 중'."""
        with self.lock:
            s, mine = self.insp.s, self.st["inspect"]
            for n, r in out["cells"].items():
                i = self.insp.idx(n)
                s["dz"][i], s["judge"][i], s["reasons"][i] = r["dz"], r["judge"], r["reason"]
                s["near"][i] = bool(r.get("near"))
                if off + self.cells_per_area <= len(mine["dz"]):
                    mine["dz"][off + i], mine["judge"][off + i] = r["dz"], r["judge"]
            s.update(current=-1, summary=out["summary"], csv=out["file"], msg="홈으로 돌아가는 중")
        self._pub_inspect()

    def inspect_confirm(self):
        """결과를 AR 로 볼 수 있게, HMI [확인] 을 누를 때까지 그 자리에서 기다림 (12-29 사용자). 정지·취소면 StopJob."""
        with self.lock:
            self.insp_ok, self.ask_no = False, getattr(self, "ask_no", 0) + 1
            msg = f"검사 끝: {self.insp.s['summary']}. AR 로 결과를 본 뒤 [확인]을 누르면 로봇이 원점으로 돌아갑니다"
            self.insp.s.update(state="deciding", current=-1, msg="확인을 기다리는 중", ask={
                "id": self.ask_no, "cell": None, "code": "INSPECT_CHECK", "msg": msg, "actions": ["home"], "value": None, "limit": None, "unit": None})
        self._pub_inspect()
        self.action("④ 단차 검사: 결과 확인을 기다리는 중 ([확인]을 누르면 원점으로)")
        try:
            while not self.insp_ok:
                self.checkpoint()
                time.sleep(0.1)
        finally:
            with self.lock:
                self.insp.s.update(ask=None, state="measuring", msg="홈으로 돌아가는 중")
            self._pub_inspect()

    def _on_inspect_decision(self, msg):
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self.lock:
            a = self.insp.s.get("ask")
            if isinstance(d, dict) and a and d.get("id") == a["id"] and d.get("choice") in a["actions"]:      # 지난 질문의 답은 무시
                self.insp_ok = True

    def inspect_done(self, error=None):
        with self.lock:
            self.insp_cancel = False
            self.insp.done(f"실패: {error}" if error else self.insp.s["summary"], self.insp.s["csv"])
            if error:
                self.insp.s.update(error=True, msg=f"단차 검사 실패: {error}")
        self._pub_inspect()

    # ------------------------------------------------------------------ HMI -> 작업
    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self._handle(c)
        if c.get("cmd") == "plan" and "req" in c:   # HMI 는 자기 요청 번호가 돌아와야 계획이 적용된 것으로 봄
            with self.lock:
                if self.st["plan_result"] is not None:
                    self.st["plan_result"] = dict(self.st["plan_result"], req=c["req"])

    def _handle(self, c):
        cmd = c.get("cmd")
        if cmd == "heartbeat":
            self.hb = time.monotonic()
            return
        if cmd == "run_stage":                      # 공정 하나만: ① 재고 측정, ③ 블록 설치
            stage = c.get("stage")
            if stage == 0:
                cmd, c = "control", {"cmd": "control", "command": "stock_measure"}
            elif stage in (1, 2):                   # ② 도 [시작] 과 같은 길로: 정지·CCTV·안전 정지가 똑같이 먹게 (12-29)
                cmd = "start"
            else:
                self.action("아직 연결되지 않은 공정입니다 (④ 단차 검사)")
                return
        self.log.info(f"[HMI] 명령: {cmd} {c.get('name', c.get('command', ''))}")
        with self.lock:
            s = self.st
            if cmd == "start" and self.inspect_busy():
                s["action"] = "단차 검사 중입니다. 끝난 뒤 [시작]을 누르세요"
            elif cmd == "start" and not self.area_codes:
                s["action"] = "시공 계획을 먼저 적용하세요"
            elif cmd == "start" and c.get("cmd") == "start" and not self.steps[2]:
                s["action"] = "계획에서 ③ 블록 설치가 꺼져 있습니다"
            elif cmd == "start" and s["state"] in (READY, STOPPED):
                s["action"] = "시작" if s["state"] == READY else "이어서 하기 시작"
                self.stop_reason = None
                self.hb = time.monotonic() if self.hb else None
                s["alarm"] = None
                s["state"] = RUNNING
                self.flat_only = c.get("cmd") == "run_stage" and c.get("stage") == 1
                self.started.set()
            elif cmd == "start" and s["state"] == DONE:
                s["action"] = "모두 끝났습니다. 새로 하려면 [계획 적용]을 다시 누르세요"
            elif cmd == "pause" and c.get("reason") == "cctv" and s["state"] in (READY, STOPPED, DONE, IDLE) and self.manual_busy:
                if self._call_motion(self.pause_cli, "MovePause", "move_pause"):
                    self.manual_paused = s["state"]
                    s["state"] = PAUSED
                    s["action"] = f"작업구역에 사람이 있음 (CCTV): {self.manual_busy} 일시정지 -> 사람이 나간 뒤 [재개]"
            elif cmd == "resume" and s["state"] == PAUSED and self.manual_paused:
                if self._call_motion(self.resume_cli, "MoveResume", "move_resume"):
                    s["state"], self.manual_paused = self.manual_paused, None
                    s["action"] = f"{self.manual_busy or '수동 조작'} 이어서"
            elif cmd == "stop" and s["state"] == PAUSED and self.manual_paused:
                self._call_move_stop()                                 # 멈춘 수동 이동을 끝냄 (이어 가지 않음)
                s["state"], self.manual_paused = self.manual_paused, None
                self.stop_reason = "HMI [정지] (수동 조작)"           # 이동이 끝나 돌아와도 다음 동작으로 가지 않게
                self.controls.clear()
                s["action"] = "수동 조작 정지"
            elif cmd == "pause" and s["state"] == RUNNING and self.flat_busy and c.get("reason") == "cctv":
                self._request_stop("작업구역에 사람이 있음 (CCTV). 평탄화는 일시정지가 안 돼 정지")
            elif cmd == "pause" and s["state"] == RUNNING and self.flat_busy:
                s["action"] = "평탄화 중에는 일시정지가 안 됩니다. 멈추려면 [정지]를 누르세요"
            elif cmd == "pause" and s["state"] == RUNNING:
                s["state"] = PAUSED
                s["action"] = "일시정지: 지금 동작이 끝나면 멈춥니다"
                self._pub(self.tamp_cmd_pub, {"cmd": "pause"})
            elif cmd == "resume" and s["state"] == PAUSED:
                self.hb = time.monotonic() if self.hb else None
                s["state"] = RUNNING
                self._pub(self.tamp_cmd_pub, {"cmd": "resume"})
            elif cmd == "stop" and s["state"] in (READY, RUNNING, PAUSED, ALARM):
                self._request_stop("HMI [정지]")
            elif cmd == "estop":
                self._call_move_stop()
                self._request_stop("HMI 비상정지", ESTOP,
                                   {"code": "E-STOP", "actions": [],
                                    "msg": "비상정지 버튼이 눌렸습니다. 주변을 확인하고 TP 비상정지를 푼 뒤 작업 노드를 다시 실행"})
            elif cmd in ("guard_stop", "robot_fault", "robot_error", "robot_disconnected"):
                code, text = {
                    "guard_stop": ("GUARD_STOP", "UI 안전 감시가 로봇을 멈춤"),
                    "robot_fault": ("ROBOT_FAULT", "두산 안전 정지"),
                    "robot_error": ("ROBOT_ERROR", "두산 오류"),
                    "robot_disconnected": ("ROBOT_LINK", "로봇 연결 끊김"),
                }[cmd]
                if s["state"] in (RUNNING, PAUSED):
                    self._request_stop(text, ALARM,
                                       {"code": code, "actions": ["stop"],
                                        "msg": f"{text}: {c.get('msg', '')}. 작업을 끝냈습니다. 원인 확인 후 작업 노드를 다시 실행"})
            elif cmd == "reset" and s["state"] == ESTOP:
                s["alarm"] = None
                s["state"] = STOPPED
            elif cmd == "action" and s["state"] == ALARM and c.get("name") == "stop":
                s["alarm"] = None
                s["state"] = STOPPED
                self.ask_answer = "stop"
            elif cmd == "action" and s["alarm"] and c.get("id", s["alarm"].get("id")) != s["alarm"].get("id"):
                self.log.warn(f"[HMI] 지난 알람({c['id']})에 대한 답이라 무시")      # 새 알람에 잘못 적용되지 않게
            elif (cmd == "action" and s["state"] == ALARM and s["alarm"]
                  and c.get("name") in s["alarm"].get("actions", [])):
                # ask() 로 물은 알람의 선택지 (정지 외): 답을 넘기고 작업을 계속
                self.ask_answer = c.get("name")
                s["alarm"] = None
                s["state"] = RUNNING
            elif cmd == "plan":
                if s["state"] not in (READY, STOPPED, DONE, IDLE):
                    s["plan_result"] = {"accepted": False, "need": len(self.order), "msg": "작업 중에는 계획을 바꿀 수 없습니다"}
                    return
                try:
                    passes, tol, ff = int(c["passes"]), float(c["tol"]), float(c["flat_force"])
                    if not (1 <= passes <= FLAT_MAX and 0 < tol <= 5):       # 12-29 chan: 횟수 = v2 쓸기 한도 1~50
                        raise ValueError
                except (KeyError, TypeError, ValueError):
                    s["plan_result"] = {"accepted": False, "need": len(self.order),
                                        "msg": "평탄화 횟수(1~50)·단차 허용(0~5 mm) 값이 올바르지 않습니다"}
                    return
                # 인도별 패턴 (2차): V 와 HHH 의 조합 12장
                try:
                    codes = {a: PL.pattern_code(c, a) for a in PL.areas(c)}
                    for a, code in codes.items():
                        CL.cells(code, CL.bed(a))
                except (ValueError, TypeError) as e:
                    s["plan_result"] = {"accepted": False, "need": 0, "msg": f"[E11 PLAN_INVALID] {e}"}
                    return
                changed = self.area_codes is not None and codes != self.area_codes
                if changed and self.area_locked and self.can_reset and self.can_reset():
                    s["plan_result"] = {"accepted": False, "need": len(self.order),
                                        "msg": f"지금은 패턴을 바꿀 수 없습니다 ({self.can_reset()}). [시작]으로 이어서 끝내세요"}
                    return
                # 설치 구역 (12-14): 위쪽 / 아래쪽 / 양쪽 인도. 놓기 시작한 뒤에는 못 바꿈
                area = c.get("area") or self.plan["area"]
                if area not in AREAS:
                    s["plan_result"] = {"accepted": False, "need": len(self.order), "msg": f"설치 구역 '{area}' 없음"}
                    return
                if area != self.plan["area"]:
                    if self.area_locked and s["state"] not in (STOPPED, DONE):
                        s["plan_result"] = {"accepted": False, "need": len(self.order),
                                            "msg": "이미 블록을 놓기 시작해서 설치 구역을 바꿀 수 없습니다 (작업 노드를 다시 켜세요)"}
                        return
                    self._set_area(area)
                reset_note = ""
                if s["state"] in (STOPPED, DONE):          # 12-15 chan: 처음부터 다시 (화면 초기화는 아래 값 검사 뒤)
                    why = self.can_reset() if self.can_reset else "작업 스크립트가 초기화를 지원하지 않음"
                    if why:
                        reset_note = f" (초기화 안 함: {why}, [시작]은 이어서 하기)"
                    else:
                        self.area_locked = False
                        reset_note = " (처음부터 다시: 진행 상황 초기화)"
                fm = c.get("flat_mode") or self.plan.get("flat_mode", "fast")
                if fm not in ("fast", "precise"):
                    s["plan_result"] = {"accepted": False, "need": len(self.order),
                                        "msg": f"평탄화 모드 '{fm}' 없음 (fast 또는 precise)"}
                    return
                self.plan.update(passes=passes, tol=tol, flat_force=ff, flat_mode=fm)
                self.plan.update({k: c[k] for k in ("pattern", "patterns", "steps") if c.get(k) is not None})
                self.steps = list(c.get("steps") or [True] * 4)
                self.area_codes, s["plan"] = codes, self.plan
                if s["state"] == IDLE:
                    s["state"], s["action"] = READY, "HMI [시작]을 기다리는 중"
                if reset_note.startswith(" (처음부터"):
                    self.reset_req = True
                    if self.waiting:                       # 이미 멈춰서 기다리는 중이면 화면은 바로 초기화
                        self._reset_view()
                s["flat"]["passes"] = passes
                s["plan_result"] = {"accepted": True, "need": len(self.order),
                                    "msg": f"계획 적용: {AREA_KO[self.plan['area']]} {len(self.order)}개" + reset_note}
                if reset_note:
                    s["action"] = "계획 적용" + reset_note
            elif cmd == "calibrate":
                s["action"] = (f"기준값은 설치 코드 고정값을 씁니다 (바닥 Z {s['calib']['floor_z']:.2f}, "
                               f"블록 두께 {s['calib']['block_t']:.2f} mm)") if s.get("calib") else "기준값 없음"
            elif cmd == "control":
                what = c.get("command")
                if what == "set_speed":
                    try:
                        v = max(10.0, min(100.0, float(c.get("value"))))
                    except (TypeError, ValueError):
                        return
                    self.speed_req = v
                    s["action"] = f"속도 {v:.0f}% (다음 동작부터)"
                elif what in ("home", "gripper_open", "gripper_close", "stock_measure", "move_joint", "move_line"):
                    if s["state"] not in (READY, STOPPED, DONE, IDLE):
                        s["action"] = "수동 조작은 대기·정지·완료 상태에서만 됩니다"
                    elif what == "move_line":
                        # 12-29 chan: HMI 직교 이동 {"delta": [dx, dy, dz] mm} → ("move_line", [dx, dy, dz])
                        try:
                            d = [float(x) for x in c.get("delta")]
                        except (TypeError, ValueError):
                            d = []
                        if len(d) == 3 and any(abs(x) > 1e-6 for x in d):
                            self.controls.append(("move_line", d))
                        else:
                            s["action"] = "직교 이동 요청이 잘못됨 (dx, dy, dz 3개 필요)"
                    elif what != "move_joint":
                        self.controls.append(what)
                    else:
                        # HMI 관절 조작 창 (2026-12-14, chan): {"pos": [J1..J6 °]} → ("move_joint", pos)
                        try:
                            pos = [float(x) for x in c.get("pos")]
                        except (TypeError, ValueError):
                            pos = []
                        if len(pos) == 6:
                            self.controls.append(("move_joint", pos))
                        else:
                            s["action"] = "관절 이동 요청이 잘못됨 (각도 6개 필요)"

    def _reset_view(self):
        """12-15 chan: HMI 로 보내는 진행 상황을 처음 상태로 (lock 잡은 상태에서). 작업 스크립트 쪽은 on_reset 이 [시작] 전에 지움."""
        s = self.st
        n = len(self.order)
        s.update(state=READY, stage=-1, stage_st=[S_WAIT] * 4, alarm=None, ok=0, fail=0, skip=0, resume=None)
        k = s["stock"]
        m = len(k["counts"])
        k.update(heights=[None] * m, counts=[None] * m, current=-1, measured=[False] * m, failed=[False] * m,
                 measuring=False, next=None, need=n)
        s["flat"] = {"pass_done": 0, "passes": self.plan["passes"], "progress": 0.0, "tool": "보관",
                     "mode": self.plan.get("flat_mode", "fast"), "phase": None, "step": None, "steps": None,
                     "before_sd": None, "predict_sd": None, "after_sd": None, "tamp": None}
        s["place"] = {"cells": [CELL_WAIT] * n, "current": -1, "phase": ""}
        s["inspect"] = {"dz": [None] * n, "judge": [J_NONE] * n, "current": -1}

    def _set_area(self, area):
        """설치 구역을 바꾸고 칸 수를 맞춤 (lock 잡은 상태 또는 시작 전에 부름)."""
        n_areas = len(area_list(area))
        n = self.cells_per_area * n_areas
        self.plan["area"] = area
        self.order = install_order(self.plan["rows"], self.plan["cols"], n_areas)
        self.st["place"]["cells"] = [CELL_WAIT] * n
        self.st["inspect"]["dz"] = [None] * n
        self.st["inspect"]["judge"] = [J_NONE] * n
        self.st["stock"]["need"] = n
        self.log.info(f"[HMI] 설치 구역: {AREA_KO[area]} ({n}칸)")

    def area(self):
        """지금 계획의 설치 구역 (upper / lower / both)."""
        with self.lock:
            return self.plan["area"]

    def codes(self):
        """계획의 인도별 패턴 코드 {"upper": "VVV..."} (계획을 받기 전에는 None)."""
        with self.lock:
            return dict(self.area_codes) if self.area_codes else None

    def step_on(self, i):
        """계획에서 켠 공정인지."""
        with self.lock:
            return bool(self.steps[i])

    def lock_area(self):
        """블록을 놓기 시작함 -> 이후 설치 구역 변경 거부."""
        with self.lock:
            self.area_locked = True

    def _request_stop(self, why, state=STOPPED, alarm=None):
        """lock 잡은 상태에서 부름."""
        self.stop_reason = why
        # 12-30 chan (2차 점검 01): 정지 전에 쌓인 수동 조작이 정지 뒤에 실행됐음 → 대기열을 버림
        # 12-30 chan (2차 점검 32): 수동 이동 일시정지 뒤 비상정지·오류가 오면 이동이 끝날 때 READY 로 되돌리던 것 → 되돌리기 예약 취소
        self.controls.clear()
        self.manual_paused = None
        self.st["state"] = state
        self.st["action"] = f"{why} -> 작업을 끝냅니다"
        if alarm:
            self.alarm_id += 1
            self.st["alarm"] = {"id": self.alarm_id, "cell": None, "value": None, "limit": None,
                                "unit": "", **alarm}

    def _call_motion(self, cli, name, srv):
        """12-30 chan: move_pause / move_resume (응답은 이 노드의 executor 가 받음). 못 보내면 False."""
        if cli is None or not cli.service_is_ready():
            self.log.error(f"[HMI] {srv} 서비스 없음 -> 필요하면 TP 비상정지를 누르세요")
            return False
        cli.call_async(getattr(self, name).Request())
        self.log.warn(f"[HMI] CCTV -> {srv} 보냄")
        return True

    def _call_move_stop(self):
        if self.stop_cli is None or not self.stop_cli.service_is_ready():
            self.log.error("[HMI] move_stop 서비스 없음 -> TP 비상정지를 누르세요")
            return
        req = self.MoveStop.Request()
        req.stop_mode = 1               # DR_QSTOP (빠른 정지, 전원은 유지)
        self.stop_cli.call_async(req)   # 응답은 이 노드의 executor 가 받음
        self.log.warn("[HMI] 비상정지 -> move_stop 보냄")

    # ------------------------------------------------------------------ 작업 -> HMI
    def wait_start(self, handler=None):
        """HMI [시작] 을 기다림 (처음 + 정지 뒤 이어서 하기). 한 번 쓰면 다음 [시작] 까지 다시 기다림.
        handler 를 주면 기다리는 동안 수동 조작을 실행한다 (작업 스크립트 스레드에서)."""
        self.waiting = True
        try:
            while not self.started.wait(0.2):
                self._take_reset()
                self.serve_controls(handler)
        finally:
            self.waiting = False
        self.started.clear()
        self._take_reset()

    def _take_reset(self):
        """[계획 적용] 초기화를 작업 스레드에서 (12-15 chan). 그 사이 블록을 들게 됐으면 안 함."""
        if not (self.reset_req and self.on_reset):
            return
        self.reset_req = False
        why = self.can_reset() if self.can_reset else None
        with self.lock:
            if why:
                self.st["action"] = f"계획 적용: 초기화 안 함 ({why}), [시작]은 이어서 하기"
                return
            # 12-31 chan (bugs_1230 1번): [계획 적용] 바로 뒤 [시작]으로 이미 RUNNING 이 됐으면 늦은 초기화가 상태를 READY 로
            #   덮어써서, 일하는 중인데 '대기'로 보였음 (시작 버튼 깜빡임·일시정지 안 먹음) → 진행 상황만 비우고 상태는 그대로
            keep = self.st["state"] if self.st["state"] not in (READY, STOPPED, DONE, IDLE) else None
            self._reset_view()
            if keep:
                self.st["state"] = keep
            self.st["action"] = "계획 적용 (처음부터 다시: 진행 상황 초기화)"
        self.on_reset()

    def serve_controls(self, handler):
        """쌓인 수동 조작·속도를 작업 스크립트 스레드에서 실행. handler(이름) 는 두산 함수를 부르는 쪽."""
        self.apply_speed()
        while handler:
            with self.lock:                         # 12-30 chan (2차 점검 01): 꺼내기와 지난 정지 이유 지우기를 한 번에 (사이에 온 정지를 안 지움)
                if not self.controls:
                    break
                what = self.controls.pop(0)
                self.stop_reason = None             # 지난 정지 이유가 남아 있으면 수동 동작이 바로 멈춤
            if what[0] == "inspect":
                text = f"④ 단차 검사 ({AREA_KO[what[1]]})"
            elif isinstance(what, tuple) and what[0] == "move_line":     # 12-29 chan
                text = "수동: 직교 이동 " + " ".join(f"{k}{x:+.0f}" for k, x in zip("XYZ", what[1]) if x)
            elif isinstance(what, tuple):         # ("move_joint", [J1..J6]) (2026-12-14, chan)
                text = "수동: 관절 이동 " + " ".join(f"{x:.0f}" for x in what[1])
            else:
                text = {"home": "수동: 홈 이동", "gripper_open": "수동: 그리퍼 열기",
                        "gripper_close": "수동: 그리퍼 닫기", "stock_measure": "수동: 재고 측정"}[what]
            self.action(text)
            with self.lock:
                if self.stop_reason:                # 꺼낸 뒤 정지가 옴: 실행 안 함
                    self.action(f"{text} 안 함 (정지)")
                    continue
                self.manual_busy = text if (what in ("home",) or (isinstance(what, tuple) and what[0] in ("move_joint", "move_line"))) else None
            try:
                handler(what)
                self.action(text + " 완료")
            except Exception as e:
                self.log.error(f"[HMI] {text} 실패: {e}")
                self.action(f"{text} 실패: {e}")
            finally:
                with self.lock:
                    self.manual_busy = None
                    if self.manual_paused and self.st["state"] == PAUSED:     # 멈춘 채 이동이 끝남: 이 일시정지만 되돌림 (ESTOP·ALARM 은 그대로)
                        self.st["state"] = self.manual_paused
                    self.manual_paused = None

    def apply_speed(self):
        v, self.speed_req = self.speed_req, None
        if v is not None and self.on_speed:
            try:
                self.on_speed(v)
                self.update(speed_pct=v)
            except Exception as e:
                self.log.error(f"[HMI] 속도 {v}% 적용 실패: {e}")

    def checkpoint(self):
        """동작 사이마다 부름: 일시정지면 기다리고, 정지면 StopJob."""
        self.apply_speed()
        while True:
            with self.lock:
                if self.stop_reason or self.insp_cancel:
                    raise StopJob(self.stop_reason or "단차 검사 취소")
                if self.st["state"] != PAUSED:
                    return
            time.sleep(0.1)

    def update(self, **kw):
        with self.lock:
            self.st.update(kw)

    def stage(self, i, text=None):
        with self.lock:
            self.st["stage"] = i
            self.st["stage_st"][i] = S_DOING
            if text:
                self.st["action"] = text

    def stage_done(self, i, text=None):
        with self.lock:
            self.st["stage_st"][i] = S_DONE
            if text:
                self.st["action"] = text

    def stock(self, i=None, count=None, height=None, failed=None, current=None, nxt="keep", measuring=None, piles=None):
        """piles: 3장씩 쌓는 방식에서 사진으로 찾은 묶음들 (HMI 가 그 자리에 그림)."""
        with self.lock:
            st = self.st["stock"]
            if i is not None:
                if count is not None or failed is not None:
                    st["counts"][i] = count
                    st["heights"][i] = None if height is None else round(height, 1)
                    st["measured"][i] = height is not None
                    st["failed"][i] = bool(failed)
            if current is not None:
                st["current"] = current
            if nxt != "keep":
                st["next"] = nxt
            if measuring is not None:
                st["measuring"] = measuring
            if piles is not None:
                st["piles"] = piles

    def cell(self, n, state, phase=None):
        """n번째(0부터)로 놓는 블록의 칸 상태."""
        idx = self.order[n]
        with self.lock:
            p = self.st["place"]
            p["cells"][idx] = state
            if state == CELL_DOING:
                p["current"] = idx
            elif p["current"] in (idx, -1) or p["cells"][p["current"]] != CELL_DOING:
                # 하던 칸이 끝났을 때만 옮김. 3칸 중 1장만 집고 남은 칸을 '대기'로 돌릴 때 -1 로 지워져 AR 에 놓을 칸이 안 보였음 (12-29)
                p["current"] = next((i for i, c in enumerate(p["cells"]) if c == CELL_DOING), -1)
            if phase is not None:
                p["phase"] = phase
            if state == CELL_DONE:
                self.st["ok"] += 1
                # 12-14: 검사 노드는 인도마다 1~12번. 양쪽이면 13번째부터 아래쪽 인도 1번
                k, local = divmod(n, self.cells_per_area)
                areas = area_list(self.plan["area"])
                self._pub(self.install_pub, {"cell_id": local + 1, "area": areas[min(k, len(areas) - 1)],
                                             "status": "PLACED"})
            elif state == CELL_FAIL:
                self.st["fail"] += 1

    def phase(self, text, action=None):
        with self.lock:
            self.st["place"]["phase"] = text
            if action:
                self.st["action"] = action

    def action(self, text):
        with self.lock:
            self.st["action"] = text

    def force(self, value, limit=None):
        with self.lock:
            self.st["force"] = round(float(value), 2)
            if limit is not None:
                self.st["force_limit"] = float(limit)
                self.st["force_warn"] = round(float(limit) * FORCE_WARN_RATIO, 1)

    def gripper(self, closed):
        with self.lock:
            self.st["gripper_closed"] = bool(closed)

    # ------------------------------------------------------------------ 다른 노드에 맡기는 단계
    def _stop_now(self):
        with self.lock:
            return self.stop_reason

    def run_flat(self, later=False):
        """② 평탄화를 v2 평탄화 노드에 맡기고 합격할 때까지. 불합격이거나 거절되면 작업자에게 물음. 정지면 StopJob.
        later: 끝까지 쓸고 쟀으면 합격을 따지지 않고 끝냄 (다진 뒤에 부른 쪽이 면을 재서 물음)."""
        area = self.plan["area"]
        if guess := flat_unmeasured(area_list(area)):        # 추정한 자리에 날을 내리지 않음 (12-29)
            left = [a for a in area_list(area) if a not in guess]
            self.ask("FLAT_AREA", f"{', '.join(AREA_KO[a] for a in guess)} 자리가 추정값이라 평탄화할 수 없습니다 (check 로 재고 areas.json 을 고친 뒤 가능). "
                     + (f"[건너뛰기]는 {AREA_KO[left[0]]}만 평탄화" if left else "[건너뛰기]는 평탄화 없이 진행"), ["skip", "stop"])
            if not left:
                return
            area = left[0]
        while True:
            self.flat_busy = True
            try:
                self.checkpoint()                    # 요청 직전에 눌린 일시정지·정지
                m = self._ask_flat(area)
            finally:
                self.flat_busy = False
            if m["state"] == "done" and m.get("pass"):
                self.log.info(f"[HMI] 평탄화 합격 ({AREA_KO[area]})")
                return
            why = m.get("reason") or "이유 없음"
            if m["state"] != "rejected" and (m.get("holding") or m.get("blocked")):      # 움직이다 멈춤 (12-30 사용자: 껐다 켜지 않고 이어서)
                self.flat_stuck = True               # 여기서 정지하면 다음 [시작] 때 작업 스크립트가 돌려놓음
                self.ask("FLAT_FAIL", f"평탄화하다 멈춤: {why}. 걸린 곳을 확인하세요. [재시도]를 누르면 로봇이 곧게 올라가 "
                         + ("스크래퍼를 받침에 돌려놓고 " if m.get("holding") else "") + "다시 평탄화합니다 / [정지]", ["retry", "stop"])
                if self.on_flat_retry is None:
                    raise StopJob("평탄화 실패")
                self.on_flat_retry()
                self.flat_stuck = False
                continue
            parts = m.get("areas") or {area: m}
            text = ", ".join(f"{AREA_KO.get(a, a)} 최대 차이 {d['worst_mm']:+.1f} mm" for a, d in parts.items() if d.get("worst_mm") is not None)
            # 끝까지 재 본 결과가 있을 때만 그대로 쓸 수 있음. both 는 두 인도 모두
            known = all("judged_mm2" in (parts.get(a) or {}) for a in area_list(area))
            if later and known:
                self.log.info(f"[HMI] 쓸기 끝: {why} ({text}) -> 다진 뒤에 판단")
                return
            choice = self.ask("FLAT_FAIL", f"평탄화 불합격: {why}" + (f" ({text})" if text else ""),
                              ["retry", "use", "stop"] if known else ["retry", "stop"])
            if choice == "use":
                self.log.warn("[HMI] 평탄화 불합격, 작업자가 그대로 사용 선택")
                return
            if choice != "retry":
                raise StopJob("평탄화 불합격")

    def run_patch(self, area, region, exclude, d, last, cells, row=None):
        """놓을 자리만 v2 로 고름 (12-29 사용자: 영역은 놓인 블록 뒤부터, 나머지는 v2). 반환: v2 의 마지막 답. 할 수 없으면 None (부른 쪽이 전처럼 직접 고름)."""
        if self._flat_gone():
            self.log.warn("[HMI] 평탄화 노드가 없어 메꾸기를 직접 함")
            return None
        self.flat_busy = True
        try:
            self.checkpoint()
            m = self._ask_flat(area, dict(region=region, exclude=exclude, d=round(d, 2), last=last, dig=PATCH_DIG, every=PATCH_EVERY, ok=PATCH_OK, row=row), cells)
        finally:
            self.flat_busy = False
            self.think(None)
        if m and m["state"] != "rejected" and (m.get("holding") or m.get("blocked")):       # 움직이다 멈춤: 이어서 움직이지 않음
            self.flat_stuck = True
            self.alarm("FLAT_FAIL", f"메꾸기 실패: {m.get('reason')}. 걸린 곳을 확인하고 [정지] -> [시작]을 누르세요."
                       + (" 로봇이 스크래퍼를 받침에 돌려놓고 이어서 합니다" if m.get("holding") else ""))
            raise StopJob("메꾸기 실패")
        if m is None or m["state"] == "rejected" or "judged_mm2" not in m:
            self.log.warn(f"[HMI] v2 메꾸기를 못 함: {(m or {}).get('reason') or '답 없음'} -> 직접 고름")
            return None
        self.log.info(f"[HMI] v2 메꾸기 끝: {m.get('reason')}, 쓸기 {m.get('strokes')}번, 최대 차이 {m.get('worst_mm')} mm")
        return m

    def think(self, cells, n=0, last=None):
        """③ 화면의 Thinking... : 어디를 쓸지 계산하는 동안만 (cells 가 None 이면 끔)."""
        with self.lock:
            self.st["place"]["think"] = {"cells": cells, "n": n + 1, "max": last} if cells else None

    def _ask_flat(self, area, patch=None, cells=""):
        """v2 에 인도 전체를 한 번 요청하고 마지막 답을 돌려줌. 정지면 정지를 보내고 답을 기다린 뒤 StopJob."""
        self.req_id += 1
        rid = f"{'patch' if patch else 'paving'}-{time.time_ns() // 1000000}-{self.req_id}"        # v2 는 같은 번호에 지난 답을 다시 주므로 노드를 껐다 켜도 안 겹치게
        names = ["lower", "upper"] if area == "both" else [area]          # v2 의 both 는 아래쪽부터
        self.flat_msgs.clear()
        last = max(1, min(int(self.plan.get("passes") or FLAT_LAST), FLAT_MAX))     # 12-29 chan: 계획의 횟수 = 인도 하나 쓸기 한도
        last = patch["last"] if patch else last
        self.flat_last = last
        self._pub(self.flat_req_pub, {"req_id": rid, "kind": "fix", "area": area, "last": last, "again": True, **(patch or {})})      # again: 멈춘 뒤의 요청은 늘 사람이 [재시도]·[시작] 을 누른 것
        self.log.info(f"[HMI] 메꾸기 요청 {cells}, 최대 {last}번 ({rid})" if patch else f"[HMI] 평탄화 요청 {AREA_KO[area]} 인도마다 최대 {last}번 ({rid})")
        with self.lock:
            if not patch:
                self.st["flat"].update(pass_done=0, passes=last * len(names), progress=0.0, tool="보관", mode="fast", tamped={})
        t0, heard, stop, stop_t, sent = time.monotonic(), False, None, 0.0, 0.0
        while True:
            now = time.monotonic()
            if stop is None and (stop := self._stop_now()):
                stop_t = now
            if stop and now - sent > 2.0:                                 # 한 번은 놓칠 수 있으므로 답이 올 때까지 되풀이
                self._pub(self.flat_req_pub, {"req_id": rid + "-stop", "kind": "stop"})
                sent = now
            while self.flat_msgs:
                m = self.flat_msgs.popleft()
                if not isinstance(m, dict):
                    continue
                if stop and m.get("req_id") == rid + "-stop" and m.get("state") == "done":      # 이미 끝나 있음
                    raise StopJob(stop)
                if m.get("req_id") != rid:
                    continue
                heard = True
                if patch:
                    self._show_patch(m, cells, last, stop)
                else:
                    self._show_flat(m, names, stop)
                if m.get("state") in ("done", "rejected", "failed"):
                    if stop:
                        self.flat_stuck = self.flat_stuck or bool(m.get("holding") or m.get("blocked"))
                        raise StopJob(stop + (". 스크래퍼를 쥔 채 멈춤: [시작]을 누르면 받침에 돌려놓고 이어서 합니다" if m.get("holding") else ""))
                    return m
            if stop and now - stop_t > (FLAT_STOP_WAIT if heard else LINK_WAIT):
                raise StopJob(f"{stop}. 평탄화 노드가 멈췄다는 답이 없음: 로봇을 확인하세요")
            if patch and not stop and not heard and now - t0 > LINK_WAIT:
                return None
            if not stop and not heard and now - t0 > LINK_WAIT:
                self.alarm("FLAT_LINK", "평탄화 노드 응답 없음 (paving.launch.py real_robot:=true 로 켰는지 확인. 따로 켜려면 ros2 run paving_flatten flatten_serve)")
                raise StopJob("평탄화 노드 없음")
            if not stop and heard and self._flat_gone():
                self.alarm("FLAT_LINK", "평탄화 도중 평탄화 노드가 꺼짐. 로봇과 스크래퍼를 확인하세요")
                raise StopJob("평탄화 노드 꺼짐")
            time.sleep(0.1)

    def tamped(self, area, lo, hi, bad):
        """다진 뒤 다시 잰 면. HMI 는 쓸기 결과가 아니라 이것으로 합격 여부를 보임 (12-29 사용자)."""
        with self.lock:
            self.st["flat"]["tamped"] = {**(self.st["flat"].get("tamped") or {}), area: {"lo": round(lo, 1), "hi": round(hi, 1), "bad": bad}}

    def _flat_gone(self):
        """v2 는 쓸 길을 계산하는 동안 조용하므로 소식이 아니라 노드가 있는지로 봄."""
        return self.node.count_publishers(FLAT_RESULT_TOPIC) == 0

    def _show_patch(self, m, cells, last, stop):
        n = m.get("strokes") or 0
        judge = m.get("state") == "running" and m.get("phase") == "judge" and n < last
        self.think(cells if judge and not stop else None, n, last)
        if m.get("state") == "running" and not stop:
            self.action(f"{cells} 메꾸기: " + ("쓸 길 계산" if judge else f"{n + 1}번째 쓸기" if m.get("phase") == "sweep" else "결과 확인"))

    def _show_flat(self, m, names, stop):
        """v2 의 답을 HMI 의 flat 상태로 옮겨 담음."""
        parts, n = m.get("areas") or {}, m.get("strokes")
        at = names.index(m["area"]) if m.get("area") in names else 0
        with self.lock:
            f = self.st["flat"]
            if parts:
                f["pass_done"] = sum((d or {}).get("strokes") or 0 for d in parts.values())
            elif n is not None:
                f["pass_done"] = at * self.flat_last + n
            if m.get("state") == "running":
                f.update(progress=min((at + (n or 0) / self.flat_last) / len(names), 1.0), tool="사용 중" if n else "보관")
                if not stop:
                    worst = m.get("worst_mm")
                    self.st["action"] = f"② {AREA_KO[names[at]]} 평탄화 {n or 0}번 쓺" + (f", 목표와 최대 {abs(worst):.1f} mm 차이" if worst is not None else "")
            elif m.get("state") in ("done", "rejected", "failed"):
                f.update(tool="집음" if m.get("holding") else "보관", progress=1.0 if m.get("pass") else f["progress"])

    def tamp_alive(self):
        return time.monotonic() - self.tamp_time <= LINK_WAIT

    def run_tamp(self):
        """② 평탄화 뒤 다짐판 다지기 (12-16 chan, 사용자 "슥삭하고 그다음에 탕탕 치는거"). 다짐판 노드에 맡기고 기다림.
        run_flat 과 같은 방식: 정지면 cancel 을 보내고 판 반납을 기다린 뒤 StopJob."""
        self.req_id += 1
        rid = self.req_id
        areas = area_list(self.plan["area"])
        old = (self.tamp_msg or {}).get("seq", 0)
        if time.monotonic() - self.tamp_time > LINK_WAIT:
            self.alarm("TAMP_LINK", "다짐판 노드 응답 없음 "
                       "(ros2 run paving_inspect tamp_flat --ros-args -p wait_request:=true 확인)")
            raise StopJob("다짐판 노드 없음")
        self._pub(self.tamp_req_pub, {"id": rid, "areas": areas})
        self.log.info(f"[HMI] 다지기 요청 {', '.join(AREA_KO[a] for a in areas)} (id {rid})")
        t0, cancel_t = time.monotonic(), None
        while True:
            stop = self._stop_now()
            if stop and cancel_t is None:
                self._pub(self.tamp_cmd_pub, {"id": rid, "cmd": "cancel"})
                cancel_t = time.monotonic()
            m = self.tamp_msg
            mine = m and m.get("id") == rid and m.get("seq", 0) > old
            if mine:
                with self.lock:
                    self.st["flat"]["tamp"] = {k: m.get(k) for k in (
                        "state", "msg", "method", "tool", "holding", "gripper_closed", "phase", "area", "spot", "spots",
                        "xs", "y", "x", "press_k", "press_n", "done", "progress", "plate_offset_mm", "bed_z", "rack_pose")}
                    if m.get("msg") and not stop:
                        self.st["action"] = "② 다지기: " + m["msg"]
                if m["state"] == "done":
                    return
                if m["state"] in ("stopped", "failed"):
                    if stop:
                        raise StopJob(stop)
                    self.alarm("TAMP_FAIL", f"다지기 실패: {m.get('msg')}. 다짐판 상태를 확인한 뒤 [정지] → [시작]")
                    raise StopJob("다지기 실패")
            elif time.monotonic() - t0 > LINK_WAIT:
                if stop:
                    raise StopJob(stop)
                self.alarm("TAMP_LINK", "다짐판 노드가 요청에 답하지 않음")
                raise StopJob("다짐판 노드 없음")
            if mine and time.monotonic() - self.tamp_time > TAMP_SILENT:
                self.alarm("TAMP_LINK", f"다짐판 노드 {TAMP_SILENT:.0f} s 무소식")
                raise StopJob("다짐판 노드 끊김")
            if cancel_t is not None and time.monotonic() - cancel_t > 300.0:
                raise StopJob(stop)
            time.sleep(0.1)

    def run_inspect(self):
        """④ 단차 검사: 설치 구역의 인도마다 검사 노드에 맡김 (양쪽이면 위쪽 → 아래쪽). 12-14"""
        areas = area_list(self.plan["area"])
        out = []
        for k, area in enumerate(areas):
            s = self._run_inspect_area(area, k * self.cells_per_area, len(areas) > 1, keep=k < len(areas) - 1)
            if s:
                out.append(f"{AREA_KO[area]}: {s}" if len(areas) > 1 else str(s))
        return " / ".join(out) if out else None

    def _run_inspect_area(self, area, offset, prefix, keep=False):
        """한 인도 검사. 결과는 HMI 상태 inspect 의 offset 부터 (인도 하나 = cells_per_area 칸) 옮겨 담음."""
        tol = self.plan["tol"]
        old = (self.insp_msg or {}).get("seq", 0)
        if time.monotonic() - self.insp_time > LINK_WAIT:
            self.alarm("INSPECT_LINK", "단차 검사 노드 응답 없음 (ros2 run paving_inspect inspect_node 확인)")
            raise StopJob("단차 검사 노드 없음")
        # 12-16: 양쪽이면 칸 번호 1~24 로 이어서. 12-17 keep_roller: 다음 인도가 있으면 롤러 반납·홈 없이 이어서 (검사 노드)
        self._pub(self.insp_req_pub, {"tol": tol, "area": area, "no_offset": offset, "keep_roller": keep})
        self.log.info(f"[HMI] 단차 검사 요청 {AREA_KO[area]} (±{tol:.1f} mm)")
        n = self.cells_per_area
        t0, cancel_t = time.monotonic(), None
        while True:
            stop = self._stop_now()
            m = self.insp_msg or {}
            if stop and cancel_t is None:
                self._pub(self.insp_req_pub, {"cancel": True})
                a = m.get("ask")
                if a:
                    self._pub(self.insp_dec_pub, {"id": a["id"], "cell": a.get("cell"), "choice": "stop"})
                cancel_t = time.monotonic()
            if m.get("seq", 0) > old:
                with self.lock:
                    ins = self.st["inspect"]
                    if len(m.get("dz", [])) == n and offset + n <= len(ins["dz"]):
                        ins["dz"][offset:offset + n] = m["dz"]
                        ins["judge"][offset:offset + n] = m["judge"]
                        cur = m.get("current", -1)
                        ins["current"] = cur + offset if cur >= 0 else -1
                    if not stop:
                        self.st["action"] = "④ " + (f"{AREA_KO[area]} " if prefix else "") + (m.get("msg") or "단차 검사 중")
                if m.get("state") == "done":
                    if stop:
                        raise StopJob(stop)
                    if m.get("error"):           # 12-16: 중간에 실패 → 완료로 넘기지 않음 (롤러를 쥔 채일 수 있어 로봇을 움직이면 안 됨)
                        self.alarm("INSPECT_FAIL", (m.get("msg") or "단차 검사 실패") + " (롤러를 쥐고 있는지 확인)")
                        raise StopJob("단차 검사 실패")
                    return m.get("summary")
            elif time.monotonic() - t0 > LINK_WAIT:
                if stop:
                    raise StopJob(stop)
                self.alarm("INSPECT_LINK", "단차 검사 노드가 요청에 답하지 않음")
                raise StopJob("단차 검사 노드 응답 없음")
            if time.monotonic() - self.insp_time > INSPECT_SILENT:
                self._pub(self.insp_req_pub, {"cancel": True})      # 살아 있으면 검사도 멈추게
                self.alarm("INSPECT_LINK", f"단차 검사 중 검사 노드 소식이 {INSPECT_SILENT:.0f}초 넘게 끊김")
                raise StopJob("단차 검사 노드 끊김")
            if cancel_t is not None and time.monotonic() - cancel_t > 120.0:
                raise StopJob(stop)
            time.sleep(0.1)

    def alarm(self, code, msg, state=ALARM):
        with self.lock:
            self.alarm_id += 1
            self.st["alarm"] = {"id": self.alarm_id, "code": code, "msg": msg, "actions": ["stop"],
                                "cell": None, "value": None, "limit": None, "unit": ""}
            self.st["state"] = state

    def ask(self, code, msg, actions):
        """작업을 멈추고 HMI 알람 패널에 선택지를 띄운 뒤 답을 기다림 (12-13 추가).
        반환: 고른 선택지 이름. 정지·비상정지면 StopJob."""
        with self.lock:
            self.alarm_id += 1
            self.ask_answer = None
            self.st["alarm"] = {"id": self.alarm_id, "code": code, "msg": msg, "actions": list(actions),
                                "cell": None, "value": None, "limit": None, "unit": ""}
            self.st["state"] = ALARM
            self.st["action"] = "작업자 선택을 기다리는 중"
        self.log.warn(f"[HMI] {code}: {msg} -> 선택 대기 {actions}")
        while True:
            with self.lock:
                ans, why = self.ask_answer, self.stop_reason
            if why:
                raise StopJob(why)
            if ans == "stop":
                raise StopJob(f"{code}: 작업자가 정지 선택")
            if ans:
                self.log.info(f"[HMI] {code}: 작업자 선택 {ans}")
                return ans
            time.sleep(0.1)

    def finish(self, state, text):
        with self.lock:
            if self.st["state"] not in (ESTOP, ALARM):
                self.st["state"] = state
            self.st["stage"] = -1
            self.st["action"] = text
            self.st["place"]["current"] = -1
            self.st["stock"]["current"] = -1
            self.st["force"] = 0.0

    def publish(self):
        with self.lock:
            if self.st["state"] == RUNNING and self.hb and time.monotonic() - self.hb > HEARTBEAT_TIMEOUT:
                if self.flat_busy:                   # v2 는 일시정지가 없고, HMI 가 없으면 [정지] 도 못 누름
                    self._request_stop("[E14] HMI 연결 끊김. 평탄화는 일시정지가 안 돼 정지")
                else:
                    self.st["state"], self.st["action"] = PAUSED, "[E14] HMI 연결 끊김 -> 일시정지"
            s = dict(self.st)
            s["robot_state"] = {RUNNING: "MOVING", ESTOP: "EMERGENCY_STOP"}.get(s["state"], "STANDBY")
            data = json.dumps(s, ensure_ascii=False)
        self.pub.publish(String(data=data))

    def close(self):
        try:
            self.publish()              # 마지막 상태 한 번 더
            time.sleep(0.2)
            self.exe.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
        except Exception:
            pass


class NullLink:
    """HMI 연결을 끈 경우 (-p hmi:=false): 모든 호출이 아무것도 안 함."""

    def __getattr__(self, name):
        return lambda *a, **k: None

    def ask(self, code, msg, actions):
        """HMI 없음: 물을 곳이 없으니 예전처럼 있는 만큼 진행 (12-13)."""
        return "partial"
