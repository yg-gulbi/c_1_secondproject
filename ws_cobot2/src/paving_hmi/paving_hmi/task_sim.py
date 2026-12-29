"""보도블럭 시공 가상 검증 노드 (로봇 없이 HMI 검증용).

/paving/cmd 를 받아 공정을 흉내 내고 /paving/status 를 10 Hz 로 발행한다.
실제 로봇 작업 노드도 같은 토픽/형식(protocol.py)만 지키면 HMI 는 그대로 쓸 수 있다.
팀 문서(00. SR별 담당 및 시험 계획표, 01. HMI 화면 구성, 01. 인터페이스 정의서)의 동작을 흉내 낸다.

공정 (전부 자동, 비전 없음 → 모든 판단은 힘으로 눌러 잰 높이)
  보정    : 바닥 기준 Z, 블록 두께 측정 (실패하면 저장 안 함, 이전 값과 차이가 크면 확인 E12)
  ① 적재대 확인 : 기둥마다 눌러서 높이 측정 → 높이 / 두께 = 쌓인 개수 (측정 실패는 0개로 세지 않음)
  ② 바닥 평탄화 : 평탄화 판 집기 → 일정 힘으로 누르며 N회 → 판 반납
  ③ 블록 설치   : 적재대에서 집기 → 이동 → 내려놓기 → 누르기 (설치 순서 번호 = 칸 번호)
                  집는 순서는 기둥 1 → 2 → 3 → 4 → 1 ... 한 장씩 (모든 기둥이 한 층씩 같이 내려감)
  ④ 단차 검사   : 설치한 블록 윗면을 눌러 높이 측정 → 합격 / 불합격 / 측정 실패 / 미설치

일부러 섞는 실패 (fail_rate 로 빈도 조절)
  PROBE_TIMEOUT, NO_STOCK, GRIP_FAIL, FORCE_OVER, INSERT_FAIL, STEP_FAIL, CALIB_INVALID, TARGET_INVALID

파라미터
  speed       : 진행 속도 배율 (기본 1.0). HMI 속도 슬라이더(%)가 여기에 곱해진다
  robot       : 'virtual' 이면 평탄화 단계(재기·쓸기)에서 두산 가상 로봇을 실제로 movel (12-15). 에뮬레이터 컨테이너가 있어야 함, ws_dsr source 필요
  robot_speed : 가상 로봇 속도 배율 (기본 3.0, paving_flatten drag_probe 실기 속도 기준)
  fail_rate   : 실패 확률 배율 (기본 1.0, 0 이면 실패 없음)
  stock_rows / stock_cols : 적재대 기둥 배치, 세로 x 가로 (기본 2 x 2, 12-14 실제 적재대와 같게. 그 전엔 4 x 1)
  stock_start : 처음 적재대에 있는 블록 수 (기본 12, 부족 알람 시험은 10)
  max_stack   : 한 기둥에 쌓을 수 있는 최대 개수 (기본 0 = 제한 없음, 12-24: 실제 작업 노드 MAX_STACK 과 같게)
  heartbeat   : HMI 연결 신호 감시 (기본 true, 끊기면 일시정지 E14)
  config_error: 설정 파일 오류 흉내 (E13). 문구를 주면 IDLE 에 머물고 계획·보정·시작을 거부
"""
import json
import os
import math
import random
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from paving_hmi import protocol as P
from paving_hmi import flat_model as FM                                   # 평탄화 v2 계획·모델 복사본 (12-14)
from paving_hmi.flat_model.plan_sweep import build_sweeps
from paving_hmi.flat_model.sweep_model import WALL_X, grid, simulate

PROBE_START_H = 60.0      # 측정 시작 높이 (바닥 기준, mm)
PLACE_LIMIT_N = 30.0      # 블록 누르기 반력 한계
PROBE_LIMIT_N = 15.0      # 높이 측정 접촉 힘
PROBE_TIMEOUT_S = 3.0     # 접촉 제한 시간
CALIB_DIFF_MM = 0.5       # 이전 보정값과 이만큼 넘게 다르면 확인 (E12)
WORK_X_MM = (200.0, 700.0)   # 가상 작업 영역 (E10 목표 좌표 검사 흉내)

# 두산 가상 로봇으로 평탄화 동작 (12-15 사용자 "로봇 모션에 따라 평탄화 되게"). robot:=virtual 일 때만.
#   날 끝 위치(paving_flatten 좌표 = FLAT PLATE TCP)를 플랜지 위치로 바꿔 movel. HMI 는 관절값 → 순기구학 → 날 끝으로 따라감.
#   가상 로봇에서 날을 똑바로 세우면(자세 0,180,0) 날 z 21 에서 x 600 까지만 닿음 (12-15 시험: 620·658 NOT REACHABLE).
#   → 가상에서만 날을 앞(+X)으로 VIRT_TILT_DEG 기울여 플랜지를 로봇 쪽으로 당김. 실기 자세가 아님 (실기는 평탄화 노드가 움직임).
VIRT_TILT_DEG = 15.0
# 12-15: 평탄화 노드 값(GripperDA_v1 기준 실측)을 그대로 불러 씀 → 시뮬·HMI·노드가 같은 숫자
from paving_scraper.flat_precise import PRECISE_PARAMS as _PP   # noqa: E402
FLAT_FLOOR_Z = _PP["prec_floor_z"]                    # 바닥 z (날이 닿을 때 손가락 z, 11.79)
FLAT_Y = _PP["prec_start_y"]                          # 쓸기 줄 y = 아래쪽 인도 (−120.15)
FLAT_Y_AREA = {"lower": FLAT_Y, "upper": _PP["upper_prec_start_y"]}     # 인도별 쓸기 줄 y (위쪽 153.11)
FAST_Z = PARAMS_FAST_Z = FLAT_FLOOR_Z + 6.4           # 빠른 모드 높이 = scraper_node fast_work_z (바닥 + 6.4 = 18.19)
FAST_X = (658.0, 360.0)                              # 고속 모드: 먼 쪽 → 로봇 쪽 (슥), 다음 회차는 반대 (삭)
FLAT_START_Z = FLAT_FLOOR_Z + _PP["prec_entry_dz"]   # 쓸기 진입 높이 (바닥 + 15)
FLAT_LIFT = 10.0          # 쓸기 사이 들기 (drag_probe lift_mm)
# drag_probe 실기 속도 mm/s: 내림 2, 끌기 10, 공중 위아래 15, 공중 이동 50 → robot_speed 배 (기본 3)
VEL = {"down": 2.0, "drag": 10.0, "air": 15.0, "move": 50.0, "probe": 15.0}


def _sd(v):
    """표준편차 (모집단). 정밀 모드 σ 전·예상·후 (12-15)."""
    v = list(v)
    if not v:
        return 0.0
    m = sum(v) / len(v)
    return (sum((x - m) ** 2 for x in v) / len(v)) ** 0.5


class PavingTaskSim(Node):
    def __init__(self):
        super().__init__("paving_task_sim")
        dp = self.declare_parameter
        self.speed = float(dp("speed", 1.0).value)
        self.fail_rate = float(dp("fail_rate", 1.0).value)
        self.stock_rows = int(dp("stock_rows", 2).value)
        self.stock_cols = int(dp("stock_cols", 2).value)
        self.max_stack = int(dp("max_stack", 0).value)          # 0 = 제한 없음
        self.use_heartbeat = bool(dp("heartbeat", True).value)
        self.config_error = str(dp("config_error", "").value) or None
        self.stock_true = self.fill_stock(int(dp("stock_start", 12).value))

        self.pub = self.create_publisher(String, P.STATUS_TOPIC, 10)
        self.create_subscription(String, P.CMD_TOPIC, self.on_cmd, 10)
        # 평탄화 v2 높이 지도 흉내 (2026-12-14): paving_flatten surface_probe·scraper_pick 과 같은 토픽·모양
        tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.surf_pub = self.create_publisher(String, P.FLAT_SURF_TOPIC, tl)
        self.plan_pub = self.create_publisher(String, P.FLAT_PLAN_TOPIC, tl)
        self.surf_runs = 0
        # 가상 로봇 연동 (12-15): robot:=virtual 이고 두산 에뮬레이터 컨테이너가 떠 있을 때만 움직인다 (실기 오동작 방지)
        self.robot_mode = str(dp("robot", "").value)
        self.robot_speed = float(dp("robot_speed", 3.0).value)
        self.ml = self.mj = self.mstop = None
        if self.robot_mode == "virtual":
            self.setup_robot()

        # 12-28 chan: 작업 노드(jhk a26eab8)처럼 [시작] 흐름에서는 ④ 를 건너뛰고, HMI [④ 단차 검사] 요청을 받아 '깊이로' 잼
        #   (/paving/inspect_request → /paving/inspect_result). insp_sec = 인도 하나 검사 시간 [s] (speed 로 나눔)
        self.depth_inspect = bool(dp("depth_inspect", False).value)
        self.insp_sec = float(dp("insp_sec", 20.0).value)
        # 12-28 chan: 깊이 결과 파일 경로 ({area} 를 인도 이름으로). 있으면 작업 노드처럼 inspect_result 의 csv 칸에 실음 (HMI 높이 지도 시험)
        self.depth_json = str(dp("depth_json", "").value)
        self.dinsp, self.dinsp_state = None, None
        if self.depth_inspect:
            self.insp_pub = self.create_publisher(String, P.INSPECT_TOPIC, tl)
            self.create_subscription(String, P.INSPECT_REQ_TOPIC, self.on_insp_req, 10)
            self.create_timer(1.0, self.pub_dinsp)
        self.dt = 0.1
        # 2026-12-14: HMI 에서 [기준 측정]을 없앴으므로 실제 작업 노드(jhk)처럼 고정값으로 시작 ([calibrate] 명령은 그대로 받음)
        self.calib = {"floor_z": -45.42, "block_t": 12.0}
        self.plan = None
        self.plan_result = None
        self.state = P.IDLE
        self.job = None
        self.manual = None          # 수동 동작 (홈 복귀 등)
        self.pending = None
        self.ext_alarm = None       # UI 안전 감시가 보낸 정지 (GUARD_STOP / ROBOT_FAULT)
        self.alarm_id = 0
        self.alarm_prev = None      # 알람 전 상태 (RUNNING / CALIB)
        self.speed_pct = 100.0
        self.gripper_closed = False
        self.last_hb = None
        self.reset_progress()
        self.create_timer(self.dt, self.tick)
        self.get_logger().info("보도블럭 가상 검증 노드 시작 (speed=%.1f, fail_rate=%.1f, 적재대 %dx%d, 블록 %d개)"
                               % (self.speed, self.fail_rate, self.stock_rows, self.stock_cols,
                                  sum(self.stock_true)))

    # ------------------------------------------------------------------ 상태
    def fill_stock(self, n, base=None):
        s = list(base) if base else [0] * (self.stock_rows * self.stock_cols)
        for _ in range(n):
            free = [i for i, c in enumerate(s) if self.max_stack <= 0 or c < self.max_stack]   # 칸당 max_stack 까지 (0 이면 제한 없음)
            if not free:
                break
            s[random.choice(free)] += 1
        return s

    def reset_progress(self):
        n = P.plan_cells(self.plan)
        ns = self.stock_rows * self.stock_cols
        self.stage = -1
        self.stage_st = [P.S_WAIT] * 4
        self.action = ""
        self.heights = [None] * ns
        self.counts = [None] * ns
        self.slot_fail = [False] * ns
        self.stock_cur = -1
        self.pick_next = 0          # 다음에 집을 기둥: 1 → 2 → 3 → 4 → 1 ... 한 장씩 (층별로 같이 내려감)
        self.pass_done = 0
        self.flat_prog = 0.0
        self.flat_x = {}         # 정밀 모드 흉내 (12-15): passes(계획 쓸기 수)·phase·step·steps·before/predict/after_sd
        self.tool = "보관"
        self.cells = [P.CELL_WAIT] * n
        self.place_cur = -1
        self.phase = ""
        self.dz = [None] * n
        self.judge = [P.J_NONE] * n
        self.insp_cur = -1
        self.force = 0.0
        self.force_limit = PROBE_LIMIT_N
        self.height = PROBE_START_H
        self.alarm = None
        self.ok = self.fail = self.skip = 0

    def chance(self, p):
        return random.random() < p * self.fail_rate

    def cell_no(self, idx):
        """칸 인덱스 → 설치 순서 번호 (1부터, 팀 문서의 칸 번호)."""
        return P.plan_order(self.plan).index(idx) + 1

    # ------------------------------------------------------------------ 명령
    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error(f"잘못된 명령: {msg.data}")
            return
        cmd = c.get("cmd")
        if cmd == "heartbeat":
            self.last_hb = time.time()
            return
        self.get_logger().info(f"명령 수신: {cmd} {c.get('name', c.get('command', ''))}")
        idle_like = (P.IDLE, P.READY, P.STOPPED, P.DONE)

        if cmd == "estop":
            self.manual = None
            self.abort(P.ESTOP)
            self.alarm_id += 1
            self.alarm = {"id": self.alarm_id, "code": "E-STOP", "actions": [],
                          "msg": "비상정지 버튼이 눌렸습니다. 주변을 확인하고 TP 비상정지를 푼 뒤 [비상정지 해제]"}
        elif cmd in ("guard_stop", "robot_fault", "robot_error", "robot_disconnected"):
            if self.state in (P.RUNNING, P.CALIB) and self.job:
                self.ext_alarm = {
                    "guard_stop": ("GUARD_STOP", f"사전 정지: {c.get('msg', '')}. 원인 확인 후 [재시도]"),
                    "robot_fault": ("ROBOT_FAULT", f"두산 안전 정지: {c.get('msg', '')}. 해제 후 [재시도]"),
                    "robot_error": ("ROBOT_ERROR", f"두산 오류: {c.get('msg', '')}. TP 확인 후 [재시도]"),
                    "robot_disconnected": ("ROBOT_LINK", "로봇 연결 끊김: 케이블 확인, bringup 재실행 후 [재시도]"),
                }[cmd]
        elif self.state == P.ESTOP:
            if cmd == "reset":
                self.alarm = None
                self.state = P.STOPPED if self.plan and self.calib else P.IDLE
        elif cmd == "control":
            self.control(c.get("command"), c.get("value"))
        elif self.config_error and cmd in ("plan", "calibrate", "start"):
            msg = f"[E13 CONFIG_INVALID] {self.config_error} → 파일을 고친 뒤 작업 노드를 다시 실행하세요"
            self.plan_result = {"accepted": False, "msg": msg, "need": 0}
            self.get_logger().error(msg)
        elif cmd == "plan" and self.state in (P.IDLE, P.READY, P.DONE, P.STOPPED):
            plan = {k: c.get(k) for k in ("area", "rows", "cols", "pattern", "passes", "flat_force", "tol", "flat_mode",
                                          "patterns", "steps")}   # 12-23 chan: 시공 계획 창 키
            plan = {k: v for k, v in plan.items() if v is not None or k in ("area", "flat_mode")}
            plan["area"] = plan["area"] or "upper"
            plan["flat_mode"] = plan["flat_mode"] or "fast"      # 12-15: 평탄화 모드 (없으면 고속)
            why = P.check_plan(plan)
            if why:                                     # E11: 계획을 받지 않고 이동 명령도 없음
                self.plan_result = {"accepted": False, "msg": f"[E11 PLAN_INVALID] {why}", "need": 0}
                self.get_logger().warning(self.plan_result["msg"])
                return
            self.plan = plan
            self.reset_progress()
            self.plan_result = {"accepted": True, "need": P.plan_cells(plan),
                                "msg": f"계획 적용: 필요 블록 {P.plan_cells(plan)}개"}
            self.state = P.READY if self.calib else P.IDLE
        elif cmd == "calibrate" and self.state in idle_like:
            self.state = P.CALIB
            self.job = self.calib_job()
        elif cmd == "start" and self.state in (P.READY, P.STOPPED) and self.plan and self.calib:
            self.state = P.RUNNING
            self.job = self.main_job()
            self.last_hb = time.time()
        elif cmd == "run_stage" and self.state in (P.READY, P.STOPPED, P.DONE) and self.plan and self.calib \
                and c.get("stage") in (0, 1, 2, 3):           # 12-23 chan: 공정 하나만
            self.state = P.RUNNING
            self.job = self.one_stage_job(int(c["stage"]))
            self.last_hb = time.time()
        elif cmd == "pause" and self.state == P.RUNNING:
            self.state = P.PAUSED
            self.force = 0.0
        elif cmd == "resume" and self.state == P.PAUSED:
            self.state = P.RUNNING
            self.last_hb = time.time()
        elif cmd == "stop" and self.state in (P.RUNNING, P.PAUSED, P.ALARM, P.CALIB):
            self.abort(P.STOPPED)
        elif cmd == "action" and self.state == P.ALARM and self.alarm:
            name = c.get("name")
            if name not in self.alarm["actions"]:
                return
            if name == "stop":
                self.abort(P.STOPPED)
            else:
                self.pending = name
                self.state = self.alarm_prev or P.RUNNING

    def control(self, command, value):
        if command == "set_speed":
            try:
                self.speed_pct = min(100.0, max(1.0, float(value)))
            except (TypeError, ValueError):
                return
            return
        if self.state not in P.MANUAL_STATES or self.manual:
            self.get_logger().warning(f"수동 조작 거부: 지금 상태({self.state})에서는 할 수 없음")
            return
        if command == "home":
            self.manual = self.manual_job("홈 위치로 이동", 2.0)
        elif command == "gripper_open":
            self.manual = self.manual_job("그리퍼 열기", 0.6, grip=False)
        elif command == "move_line":                     # 12-29 chan: HMI 직교 이동
            self.manual = self.manual_job("직교 이동", 1.0)
        elif command == "move_joint":                    # HMI 관절 조작 창 (2026-12-14): 가상은 시간만 보냄
            self.manual = self.manual_job("관절 이동", 1.5)
        elif command == "gripper_close":
            self.manual = self.manual_job("그리퍼 닫기", 0.6, grip=True)

    def manual_job(self, text, sec, grip=None):
        self.action = f"[수동] {text}"
        t = 0.0
        while t < sec:
            yield
            t += self.dt * self.speed * self.speed_pct / 100.0
        if grip is not None:
            self.gripper_closed = grip
        if text.startswith("홈"):
            self.height = PROBE_START_H
        self.action = f"[수동] {text} 완료"

    def abort(self, new_state):
        """정지/비상정지: 진행 결과는 유지하고, 하던 일은 처음 상태로 되돌린다."""
        self.job = None
        self.robot_stop()          # 가상 로봇이 움직이는 중이면 멈춤 (12-15)
        if self.ml is not None:
            self.robot_ready = False
        self.ext_alarm = None
        for i, c in enumerate(self.cells):
            if c in (P.CELL_DOING, P.CELL_FAIL):
                if c == P.CELL_FAIL:
                    self.fail -= 1
                self.cells[i] = P.CELL_WAIT
        self.stage_st = [P.S_WAIT if s in (P.S_DOING, P.S_ALARM) else s for s in self.stage_st]
        if self.tool != "보관":
            self.tool = "집음 (정지)"
        prev = self.state
        self.state = new_state
        if new_state == P.STOPPED and not (self.plan and self.calib):
            self.state = P.IDLE
        if prev == P.CALIB or self.alarm_prev == P.CALIB and prev == P.ALARM:
            self.action = "보정 중단 (이전 값 유지)"
        else:
            self.action = "정지됨" if new_state == P.STOPPED else "비상정지"
        self.force, self.phase, self.flat_prog = 0.0, "", 0.0
        self.alarm = None
        self.alarm_prev = None
        self.stock_cur = self.place_cur = self.insp_cur = -1

    # ------------------------------------------------------------------ 진행
    # ---- 12-28 chan: 깊이 단차 검사 흉내 (depth_inspect:=true)
    def _dstate(self):
        dims = ((self.plan or {}).get("rows", 3), (self.plan or {}).get("cols", 4))
        if self.dinsp_state is not None and getattr(self, "dinsp_dims", None) != dims and not self.dinsp:
            self.dinsp_state = None      # 12-28 chan: 계획 전(3x4 기본)에 만든 것 → 4x3 계획과 안 맞아 HMI 가 한 인도만 그렸음
        if self.dinsp_state is None:
            self.dinsp_dims = dims
            rc = (self.plan or {}).get("rows", 3) * (self.plan or {}).get("cols", 4)
            try:
                from paving_inspect.hmi_state import InspectState
                self.dinsp_state = InspectState((self.plan or {}).get("rows", 3), (self.plan or {}).get("cols", 4))
            except Exception:                                    # noqa: BLE001  paving_inspect 가 없으면 같은 모양만
                self.dinsp_state = type("S", (), {})()
                self.dinsp_state.s = {"state": "idle", "current": -1, "dz": [None] * rc, "judge": [0] * rc, "seq": 0,
                                      "msg": "요청 대기", "error": False, "summary": None, "ask": None}
        return self.dinsp_state

    def pub_dinsp(self):
        self.insp_pub.publish(String(data=json.dumps(self._dstate().s, ensure_ascii=False)))

    def on_insp_req(self, msg):
        try:
            d = json.loads(msg.data or "{}")
        except json.JSONDecodeError:
            return
        st = self._dstate()
        if d.get("cancel"):                                      # HMI 정지·종료 → 하던 검사만 멈춤 (새 검사로 보지 않음)
            if self.dinsp:
                self.dinsp, self.stage, self.stage_st[3] = None, -1, P.S_WAIT
                st.s.update(state="done", error=True, msg="단차 검사 실패: 취소됨", summary="실패: 취소됨")
                self.pub_dinsp()
            return
        why = ("작업 노드가 일하는 중" if self.state not in (P.READY, P.STOPPED, P.DONE, P.IDLE) or self.dinsp else
               "시공 계획을 먼저 적용하세요" if not self.plan else None)
        self.get_logger().info(f"[HMI] 단차 검사 요청 {d}" + (f" -> 안 함: {why}" if why else ""))
        n = len(st.s["dz"])
        st.s.update(state="measuring", current=-1, dz=[None] * n, judge=[0] * n, seq=st.s["seq"] + 1, msg="측정 중",
                    tol=d.get("tol"), no_offset=int(d.get("no_offset") or 0), ask=None, summary=None, error=False,
                    area=d.get("area") or "upper", csv=None)     # 12-28 chan: 인도 (작업 노드 hmi_link 처럼). 없으면 아래쪽도 위쪽으로 보였음
        if why:
            st.s.update(state="done", error=True, msg=f"단차 검사 실패: {why}", summary=f"실패: {why}")
        else:
            self.dinsp = {"t0": time.time(), "dur": self.insp_sec / max(self.speed, 0.05), "off": int(d.get("no_offset") or 0)}
            self.stage, self.stage_st[3] = 3, P.S_DOING
            self.action = "④ 단차 검사 (깊이, 모의)"
        self.pub_dinsp()

    def dinsp_tick(self):
        if not self.dinsp:
            return
        st, el = self._dstate().s, time.time() - self.dinsp["t0"]
        st["msg"] = f"깊이 촬영·판정 중 ({el:.0f}초)"
        if el < self.dinsp["dur"]:
            return
        tol, order, off = float(st.get("tol") or self.plan.get("tol") or 1.0), P.plan_order(self.plan), self.dinsp["off"]
        npass = nfail = 0
        for k in range(len(st["dz"])):
            if off + k >= len(order):
                break
            idx = order[off + k]
            if self.cells[idx] != P.CELL_DONE:
                self.judge[idx] = P.J_NOT_INST
                continue
            dz = round(random.gauss(0, tol * 0.35), 2)
            j = P.J_PASS if abs(dz) <= tol else P.J_FAIL
            i = self.dinsp_state.idx(k + 1) if hasattr(self.dinsp_state, "idx") else k     # 설치번호 → 화면 칸 (InspectState 와 같게)
            st["dz"][i], st["judge"][i] = dz, j
            self.dz[idx], self.judge[idx] = dz, j
            npass, nfail = npass + (j == P.J_PASS), nfail + (j == P.J_FAIL)
        path = self.depth_json.format(area=st.get("area") or "upper") if self.depth_json else None
        st.update(state="done", current=-1, summary=f"합격 {npass} · 불합격 {nfail}", msg="검사 끝",
                  csv=path if path and os.path.exists(path) else None)
        self.dinsp, self.stage, self.stage_st[3] = None, -1, P.S_DONE
        self.action = f"④ 단차 검사 끝 (모의): {st['summary']}"
        self.pub_dinsp()

    def tick(self):
        self.dinsp_tick()
        # E14: 자동 운전 중 HMI 신호가 끊기면 지금 동작을 멈추고 일시정지 (다시 연결되면 [재개])
        if (self.use_heartbeat and self.state == P.RUNNING and self.last_hb
                and time.time() - self.last_hb > P.HEARTBEAT_TIMEOUT):
            self.state = P.PAUSED
            self.force = 0.0
            self.action = "[E14] HMI 연결 끊김 → 일시정지"
            self.get_logger().warning(self.action)
        if self.state in (P.RUNNING, P.CALIB) and self.job:
            try:
                next(self.job)
            except StopIteration:
                self.job = None
        elif self.manual:
            try:
                next(self.manual)
            except StopIteration:
                self.manual = None
        self.publish()

    def wait(self, sec, fn=None):
        """sec 초 동안 진행 (일시정지 중에는 tick 이 안 불려서 시간도 멈춤). fn(x: 0~1) 로 값 갱신."""
        t = 0.0
        while t < sec:
            if self.ext_alarm:                      # 안전 감시가 멈춤 → 알람, 재시도하면 이 동작을 처음부터
                code, msg = self.ext_alarm
                self.ext_alarm = None
                yield from self.raise_alarm(code, msg, ["retry"])
                t = 0.0
            if fn:
                fn(t / sec)
            yield
            t += self.dt * self.speed * self.speed_pct / 100.0
        if fn:
            fn(1.0)

    # ------------------------------------------------------------------ 가상 로봇 (12-15)
    def setup_robot(self):
        try:
            out = subprocess.run(["docker", "ps", "--format", "{{.Names}}"], capture_output=True, text=True, timeout=5).stdout
        except Exception as e:      # noqa: BLE001
            out = ""
            self.get_logger().error(f"docker 확인 실패: {e}")
        if "dsr01_emulator" not in out.split():
            self.get_logger().error("robot:=virtual 인데 두산 에뮬레이터(dsr01_emulator)가 없음 → 로봇 안 움직임 (실기에는 보내지 않음)")
            return
        try:
            from dsr_msgs2.srv import CheckMotion, MoveJoint, MoveLine, MoveStop
        except ImportError:
            self.get_logger().error("dsr_msgs2 없음 → ws_dsr install 을 source 하고 실행")
            return
        pre = "/dsr01/dsr_controller2/motion/"
        self._MoveLine, self._MoveJoint, self._MoveStop = MoveLine, MoveJoint, MoveStop
        self.ml = self.create_client(MoveLine, pre + "move_line")
        self.mj = self.create_client(MoveJoint, pre + "move_joint")
        self.mstop = self.create_client(MoveStop, pre + "move_stop")
        self._CheckMotion = CheckMotion
        self.mcheck = self.create_client(CheckMotion, pre + "check_motion")
        self.robot_ready = False
        self.get_logger().info(f"가상 로봇 연동: 평탄화 단계에서 movel (속도 x{self.robot_speed}, 날 기울기 {VIRT_TILT_DEG}°)")

    def robot_on(self):
        return self.ml is not None and self.ml.service_is_ready()

    def _call(self, cli, req, tick=None):
        """비동기 동작(sync_type 1)을 보내고 check_motion 이 IDLE(0) 이 될 때까지 yield. 일시정지여도 로봇은 그 동작을 끝까지 함.
        12-15: 처음엔 동기(0)로 보냈더니 이동하는 동안 컨트롤러가 힘·외력 요청에 답을 안 해서 HMI 에 "힘 값 지연" 경고가 계속 뜸
        (guard.force_stale). 비동기로 보내고 상태만 물으면 이동 중에도 힘 감시가 됨."""
        req.sync_type = 1
        fut = cli.call_async(req)
        while not fut.done():
            yield
        r = fut.result()
        if not (r and r.success):
            return False
        t0 = time.time()
        while True:
            yield                                   # tick 0.1 s 마다 한 번 물음
            if tick:
                tick(time.time() - t0)
            if time.time() - t0 < 0.2:              # 보낸 직후는 아직 IDLE 일 수 있음
                continue
            c = self.mcheck.call_async(self._CheckMotion.Request())
            while not c.done():
                yield
            st = c.result()
            if st is not None and st.status == 0:
                return True

    def blade(self, x, z, vel, y=FLAT_Y, tick=None):
        """날 끝 (x, y, z) 로 직선 이동. 날을 +X 로 VIRT_TILT_DEG 기울인 자세(ZYZ 0, 180-θ, 0)의 플랜지 목표로 바꿈.
        tick(경과 s): 이동 중 0.1 s 마다 (진행 비율 계산용, 12-15)."""
        th = math.radians(VIRT_TILT_DEG)
        L = P.FLAT_TCP_MM
        pos = [x - L * math.sin(th), y, z + L * math.cos(th), 0.0, 180.0 - VIRT_TILT_DEG, 0.0]
        v = vel * self.robot_speed * self.speed * self.speed_pct / 100.0
        ok = yield from self._call(self.ml, self._MoveLine.Request(pos=pos, vel=[v, 30.0], acc=[v * 2, 60.0], sync_type=0), tick)
        if not ok:
            self.get_logger().warn(f"movel 실패: 날 x {x:.1f} z {z:.1f}")
        return ok

    def robot_to_start(self):
        """처음 한 번: 홈 관절 자세 → 시작점 위 (x 600, z 80) → 시작 높이 + 들기."""
        if self.robot_ready:
            return
        self.action = "가상 로봇: 평탄화 시작점으로"
        yield from self._call(self.mj, self._MoveJoint.Request(pos=[0.0, 0.0, 90.0, 0.0, 90.0, 0.0], vel=40.0, acc=60.0, sync_type=0))
        yield from self.blade(600.0, 80.0, VEL["move"])
        yield from self.blade(600.0, FLAT_START_Z + FLAT_LIFT, VEL["air"])
        self.robot_ready = True

    def robot_stop(self):
        if self.mstop is not None and self.mstop.service_is_ready():
            self.mstop.call_async(self._MoveStop.Request(stop_mode=2))    # DR_SSTOP: 천천히 멈춤

    def sim_surface(self, tag, xs, truth):
        """surface_probe 흉내: 점마다 0.15 s, 가끔 안 닿음(null). 잰 z 목록을 돌려줌.
        가상 로봇이 있으면 (12-15) 점마다 위로 → 그 x 로 → 자갈 윗면까지 눌러 내려감 → 다시 위로."""
        self.surf_runs += 1
        msg = {"run": f"sim_{self.surf_runs:03d}_s04_surf", "tag": tag, "y": FLAT_Y, "floor_z": FLAT_FLOOR_Z, "xs": xs,
               "pts": [], "state": "measuring"}
        self.action = f"자갈 윗면 재기 ({'쓸기 전' if tag == 'before' else '다시 재기'})"
        robot = self.robot_on()
        if robot:
            yield from self.robot_to_start()
        for x in xs:
            if robot:
                yield from self.blade(x, FLAT_START_Z + FLAT_LIFT, VEL["move"])
                yield from self.blade(x, truth[x], VEL["probe"])
                yield from self.blade(x, FLAT_START_Z + FLAT_LIFT, VEL["air"])
            else:
                yield from self.wait(0.15)
            z = None if random.random() < 0.04 else round(truth[x], 2)
            if self.flat_x.get("phase") in ("measure", "remeasure"):
                self.flat_x["step"] = (self.flat_x.get("step") or 0) + 1      # 정밀 모드 상태 칸 (12-15)
            msg["pts"].append({"x": x, "z": z})
            self.surf_pub.publish(String(data=json.dumps(msg)))
        msg["state"] = "ok"
        self.surf_pub.publish(String(data=json.dumps(msg)))
        return msg["pts"]

    def raise_alarm(self, code, msg, actions, cell=None, value=None, limit=None, unit=""):
        """알람을 띄우고 사용자의 선택을 기다린다. 선택한 키를 돌려준다."""
        self.alarm_prev = self.state if self.state in (P.RUNNING, P.CALIB) else P.RUNNING
        self.state = P.ALARM
        self.alarm_id += 1
        self.alarm = {"id": self.alarm_id, "code": code, "msg": msg, "actions": actions + ["stop"],
                      "cell": cell, "value": None if value is None else round(float(value), 2),
                      "limit": None if limit is None else round(float(limit), 2), "unit": unit}
        if self.stage >= 0:
            self.stage_st[self.stage] = P.S_ALARM
        self.force = 0.0
        self.pending = None
        self.get_logger().warning(f"[{code}] {msg}")
        while self.pending is None:
            yield
        act, self.pending, self.alarm = self.pending, None, None
        if self.stage >= 0:
            self.stage_st[self.stage] = P.S_DOING
        return act

    def probe(self, target_h, contact=True):
        """위에서 눌러 내려가며 높이 측정 (접촉하면 힘이 PROBE_LIMIT 까지 올라감)."""
        self.force_limit = PROBE_LIMIT_N * 1.5

        def down(x):
            self.height = PROBE_START_H - (PROBE_START_H - target_h) * min(1.0, x / 0.8)
            self.force = (PROBE_LIMIT_N * (x - 0.8) / 0.2 if contact and x > 0.8 else 0.0) + random.uniform(-0.2, 0.2)
        yield from self.wait(1.0, down)
        self.force = 0.0
        self.height = PROBE_START_H

    def set_stage(self, i):
        self.stage = i
        self.stage_st[i] = P.S_DOING

    def end_stage(self, i):
        self.stage_st[i] = P.S_DONE

    # ------------------------------------------------------------------ 공정
    def calib_job(self):
        """기준 높이 보정 (SR-F02). 접촉 실패나 중단이면 새 값을 저장하지 않는다."""
        while True:
            self.action = "보정: 바닥 기준 높이 측정"
            if self.chance(0.05):
                yield from self.probe(-5.0, contact=False)
                act = yield from self.raise_alarm("PROBE_TIMEOUT", "보정: 바닥 측정 시간 안에 접촉 없음",
                                                  ["retry"], value=PROBE_TIMEOUT_S, limit=PROBE_TIMEOUT_S, unit="s")
                continue
            yield from self.probe(0.0)
            floor_z = round(random.gauss(5.0, 0.05), 2)
            self.action = "보정: 기준 블록 두께 측정"
            yield from self.probe(20.0)
            new = {"floor_z": floor_z, "block_t": round(random.gauss(20.0, 0.05), 2)}
            if self.calib and self.chance(0.3):          # 가상: 이전 값과 크게 다름
                new["floor_z"] = round(new["floor_z"] + random.choice([-1, 1]) * random.uniform(0.8, 1.5), 2)
            if self.calib:
                diff = abs(new["floor_z"] - self.calib["floor_z"])
                if diff > CALIB_DIFF_MM:
                    act = yield from self.raise_alarm(
                        "CALIB_INVALID", f"바닥 기준이 이전 값과 {diff:.2f}mm 다릅니다 "
                        f"({self.calib['floor_z']:.2f} → {new['floor_z']:.2f}). 맵이 움직였는지 확인",
                        ["redo", "use"], value=diff, limit=CALIB_DIFF_MM, unit="mm")
                    if act == "redo":
                        continue
            self.calib = new
            break
        self.action = "보정 완료"
        self.state = P.READY if self.plan else P.IDLE
        if self.stage_st != [P.S_WAIT] * 4:
            self.state = P.STOPPED

    def one_stage_job(self, i):
        """12-23 chan: [공정 하나만 실행]. 끝나면 준비 상태로 (다른 공정 상태는 그대로)."""
        fn = [self.stage_stock, self.stage_flat, self.stage_place, self.stage_inspect][i]
        self.set_stage(i)
        yield from fn()
        self.end_stage(i)
        self.stage = -1
        self.state = P.READY
        self.action = f"{P.STAGES[i]} 끝 (하나만 실행)"

    def main_job(self):
        stages = [self.stage_stock, self.stage_flat, self.stage_place, self.stage_inspect]
        steps = (self.plan or {}).get("steps") or [True] * 4     # 12-23 chan: 시공 계획 창에서 끈 공정은 건너뜀
        for i, fn in enumerate(stages):
            if not steps[i]:
                self.stage_st[i] = P.S_DONE
                continue
            if i == 3 and self.depth_inspect:                     # 12-28 chan: 작업 노드와 같게 흐름 안 ④ 는 건너뜀
                self.stage_st[i] = P.S_DONE
                self.action = "④ 단차 검사: inspect:=false -> 건너뜀 (HMI 요청으로 깊이 검사)"
                continue
            if self.stage_st[i] != P.S_DONE:
                self.set_stage(i)
                yield from fn()
                self.end_stage(i)
        self.stage = -1
        self.state = P.DONE
        self.action = "시공 완료"
        self.get_logger().info(f"시공 완료: 완료 {self.ok}, 건너뜀 {self.skip}")

    def next_slot(self):
        """다음에 집을 기둥. pick_next 부터 돌아가며 블록이 있는 첫 기둥 (빈 기둥·측정 실패는 건너뜀)."""
        n = len(self.counts)
        for k in range(n):
            i = (self.pick_next + k) % n
            if self.counts[i]:
                return i
        return None

    def need_blocks(self):
        return sum(1 for c in self.cells if c in (P.CELL_WAIT, P.CELL_FAIL))

    # ① 적재대 확인
    def stage_stock(self):
        t = self.calib["block_t"]
        while True:
            i = 0
            while i < len(self.stock_true):
                self.stock_cur = i
                self.action = f"적재대 {i + 1}번 기둥 높이 측정"
                h_true = self.stock_true[i] * t + random.gauss(0, 0.15)
                if self.chance(0.04):           # 측정 중 접촉이 안 잡힘
                    yield from self.probe(-5.0, contact=False)
                    act = yield from self.raise_alarm(
                        "PROBE_TIMEOUT", f"적재대 {i + 1}번 기둥: 측정 시간 안에 접촉 없음", ["retry", "skip"],
                        value=PROBE_TIMEOUT_S, limit=PROBE_TIMEOUT_S, unit="s")
                    if act == "skip":           # 측정 실패: 0개로 세지 않는다 (SR-F03)
                        self.heights[i], self.counts[i], self.slot_fail[i] = None, None, True
                        i += 1
                    continue
                yield from self.probe(max(h_true, 0.0))
                self.heights[i] = round(max(h_true, 0.0), 1)
                self.counts[i] = int(round(self.heights[i] / t))
                self.slot_fail[i] = False
                i += 1
            self.stock_cur = -1
            have, need = sum(c or 0 for c in self.counts), self.need_blocks()
            cap = len(self.stock_true) * self.max_stack if self.max_stack > 0 else need   # 제한 없으면 필요한 만큼 다 올릴 수 있음
            if have >= min(need, cap):
                extra = f", 모자란 {need - have}개는 설치 중 보충" if have < need else ""
                self.action = f"적재대 확인 완료: {have}개 (필요 {need}개{extra})"
                return
            act = yield from self.raise_alarm(
                "NO_STOCK", f"적재대 블록 부족: {have}개 / 필요 {need}개. 로봇 정지 상태에서 블록을 채운 뒤 [보충 후 재측정]",
                ["remeasure"], value=have, limit=need, unit="개")
            if act == "remeasure":              # 가상: 사람이 블록을 채웠다고 가정
                self.stock_true = self.fill_stock(need - sum(self.stock_true) + 2, self.stock_true)

    def flat_fast_robot(self, passes, f):
        """고속 모드를 가상 로봇으로 (12-15): scraper_node fast 처럼 정해진 높이로 인도 끝~끝을 passes 회 (슥·삭 번갈아),
        고른 인도마다. 높이는 안 잼 (HMI 자갈 단면은 평평한 모래 + 관절값 날). 상태 passes·pass_done 은 인도 전체 합."""
        areas = P.plan_areas(self.plan)
        total = passes * len(areas)
        self.pass_done = 0
        yield from self.robot_to_start()
        for area in areas:
            y = FLAT_Y_AREA.get(area, FLAT_Y)
            ak = P.AREAS.get(area, area)
            a, b = FAST_X
            yield from self.blade(a, FLAT_START_Z + FLAT_LIFT, VEL["move"], y)
            yield from self.blade(a, FAST_Z, VEL["down"] * 3, y)
            for k in range(passes):
                x0, x1 = (a, b) if k % 2 == 0 else (b, a)
                self.action = f"평탄화 고속 {ak} {k + 1}/{passes}회 ({'슥' if k % 2 == 0 else '삭'}, 가상 로봇)"
                dur = abs(x1 - x0) / (VEL["drag"] * self.robot_speed * self.speed * self.speed_pct / 100.0)

                def tick(t, dur=dur):
                    self.flat_prog = min(1.0, t / dur)
                    self.force = f + random.gauss(0, f * 0.06)
                yield from self.blade(x1, FAST_Z, VEL["drag"], y, tick)
                self.pass_done += 1
                self.flat_prog = 0.0
            self.force = 0.0
            yield from self.blade(a if passes % 2 == 0 else b, FLAT_START_Z + FLAT_LIFT, VEL["air"], y)
        self.pass_done = total

    def flat_precise(self, f):
        """정밀 모드 (12-15). 평탄화 v2 흉내 (2026-12-14): 30점 재기 → 실제 계획기(flat_model.plan_sweep.build_sweeps, robust)로 계획
        → 쓸기 → 모델 결과 + 잡음으로 다시 재기. 토픽(/paving/flat_surface·flat_plan)·모양은 실제 paving_flatten 과 같음 (HMI 자갈 단면).
        robot:=virtual 이면 가상 로봇이 drag_probe 순서로 실제로 움직임 (HMI 는 관절값으로 날을 따라감), 아니면 날 x 를 40 mm/s 로 보냄.
        상태 칸은 jhk scraper_node 정밀 모드와 같음: flat.phase(measure·plan·sweep·remeasure)·step/steps·passes(쓸기 수)·σ 전/예상/후.
        계획 계산 약 10 s 는 스레드에서."""
        fx = self.flat_x
        self.pass_done = 0
        # 재는 x = jhk 정밀 모드와 같은 30점 (flat_plan.probe_xs: 640→370 10 mm 28점 + 양 끝 654·361, 먼 쪽부터). 12-15, 그 전 파트1 원본 27점
        xs = FM.probe_xs(FM.PARAMS)
        ph = random.uniform(0, 6.3)
        truth = {x: 14.0 + 2.2 * math.sin(x / 45.0 + ph) + 1.2 * math.sin(x / 17.0 + 2 * ph) + random.gauss(0, 0.3)
                 for x in xs}
        fx.update(phase="measure", step=0, steps=len(xs), passes=None, before_sd=None, predict_sd=None, after_sd=None)
        before = yield from self.sim_surface("before", xs, truth)
        bx = [q["x"] for q in before if q["z"] is not None]
        bz = [q["z"] for q in before if q["z"] is not None]
        T = FM.trap_mean(bx, bz)
        fx.update(phase="plan", step=None, steps=None, before_sd=round(_sd(bz), 2))
        self.action = "쓸기 계획 계산 (평탄화 v2 계획기)"
        fut = threading.Thread(target=lambda: self._plan_out.update(r=build_sweeps(bx, bz, T, FM.PARAMS)), daemon=True)
        self._plan_out = {}
        fut.start()
        while fut.is_alive():
            yield
        sweeps, info = self._plan_out["r"]
        Tp = info.get("T_plan") or T
        g = grid(bx, bz)
        pred = [dict(s_) for s_ in sweeps]
        simulate(g, pred, Tp)
        pz = [round(g[int(round(x)) - WALL_X[0]], 2) for x in xs]
        plan = {"run": f"sim_scr_{self.surf_runs:03d}", "state": "planned", "T": round(Tp, 3), "xs": xs,
                "sweeps": [{"x0": s_["x0"], "x1": s_["x1"], "dir": "+X" if s_["x1"] > s_["x0"] else "-X", "z": s_["z"],
                            "cut": s_["cut"], "cap": s_.get("cap"), "label": s_["label"]} for s_ in sweeps],
                "predict_z": pz, "predict_sd": round(_sd(pz), 2)}
        self.plan_pub.publish(String(data=json.dumps(plan)))
        yield from self.wait(1.0)
        n = len(sweeps)
        fx.update(phase="sweep", passes=n, predict_sd=plan["predict_sd"])
        plan["state"] = "sweeping"
        robot = self.robot_on()
        if robot:   # 가상 로봇 (12-15): drag_probe 와 같은 순서로 실제로 움직임. sweep_k·sweep_x 는 안 보냄 → HMI 는 관절값으로 따라감
            self.plan_pub.publish(String(data=json.dumps(plan)))
        for k, s_ in enumerate(plan["sweeps"] if robot else []):
            self.action = f"평탄화 쓸기 {k + 1}/{n}: x {s_['x0']:.0f} → {s_['x1']:.0f}, 날 z {s_['z']:.1f} (가상 로봇)"
            self.pass_done = k
            yield from self.blade(s_["x0"], FLAT_START_Z + FLAT_LIFT, VEL["move"])      # 들고 꽂을 x 위로
            yield from self.blade(s_["x0"], FLAT_START_Z, VEL["air"])                   # 시작 높이로
            yield from self.blade(s_["x0"], s_["z"], VEL["down"])                       # 날 높이까지 천천히 내림
            self.force = f + random.gauss(0, f * 0.06)
            yield from self.blade(s_["x1"], s_["z"], VEL["drag"])                       # 끌기
            yield from self.blade(s_["x1"], FLAT_START_Z + FLAT_LIFT, VEL["air"])       # 들기
            self.force = 0.0
        for k, s_ in enumerate([] if robot else plan["sweeps"]):
            self.action = f"평탄화 쓸기 {k + 1}/{n}: x {s_['x0']:.0f} → {s_['x1']:.0f}, 날 z {s_['z']:.1f}"
            plan["sweep_k"] = k
            self.pass_done = k

            def step(x, s_=s_):
                plan["sweep_x"] = round(s_["x0"] + (s_["x1"] - s_["x0"]) * x, 1)
                self.flat_prog = x
                self.force = f + random.gauss(0, f * 0.06)
                self.plan_pub.publish(String(data=json.dumps(plan)))
            yield from self.wait(abs(s_["x1"] - s_["x0"]) / 40.0, step)
            plan.pop("sweep_x", None)
            self.flat_prog = 0.0
            self.plan_pub.publish(String(data=json.dumps(plan)))
            yield from self.wait(0.8)                     # 날 들고 다음 꽂는 곳으로
        for key in ("sweep_k", "sweep_x"):
            plan.pop(key, None)
        plan["state"] = "swept"
        self.plan_pub.publish(String(data=json.dumps(plan)))
        self.pass_done = n
        self.flat_prog = 0.0
        self.force = 0.0
        fx.update(phase="remeasure", step=0, steps=len(xs))
        after = {x: z + random.gauss(0, 0.3) for x, z in zip(xs, pz)}
        pts = yield from self.sim_surface("after", xs, after)
        plan["state"] = "done"
        self.plan_pub.publish(String(data=json.dumps(plan)))
        fx.update(phase=None, step=None, steps=None, after_sd=round(_sd([q["z"] for q in pts if q["z"] is not None]), 2))

    # ② 바닥 평탄화
    def stage_flat(self):
        # 12-23 chan: 로봇 없이 흉내낼 때도 인도마다 passes 회 (상태 passes 가 인도 전체 합이라 맞춤)
        passes, f = self.plan["passes"] * len(P.plan_areas(self.plan)), self.plan["flat_force"]
        while True:
            self.tool = "집는 중"
            self.action = "평탄화 판 집기"
            yield from self.wait(1.2)
            if self.chance(0.06):
                self.tool = "보관"
                yield from self.raise_alarm("GRIP_FAIL", "평탄화 판 집기 실패 (그리퍼 닫힘 신호 없음)", ["retry"])
                continue
            break
        self.tool = "집음"
        self.gripper_closed = True
        self.force_limit = f * 1.5
        if self.plan.get("flat_mode") == "precise":    # 정밀 모드 (12-15): 평탄화 v2 흉내 + jhk scraper_node 와 같은 상태 칸
            yield from self.flat_precise(f)
            passes = self.pass_done
        elif self.robot_on():                           # 고속 + 가상 로봇 (12-15 사용자 "왜 평탄화 안 함?")
            yield from self.flat_fast_robot(passes, f)
            passes = self.pass_done
        while self.pass_done < passes:
            p = self.pass_done
            self.action = f"평탄화 {p + 1}/{passes}회: {f:.0f}N 으로 누르며 이동"
            over = self.chance(0.06)

            def sweep(x):
                self.flat_prog = x
                self.height = 0.0
                self.force = f + random.gauss(0, f * 0.06) + (f * 0.8 * (x - 0.5) / 0.2 if over and x > 0.5 else 0)
            yield from self.wait(2.5 if not over else 1.6, sweep)
            if over:
                self.flat_prog = 0.0
                yield from self.raise_alarm("FORCE_OVER", f"평탄화 {p + 1}회차: 힘 한계 초과 (바닥에 걸림)", ["retry"],
                                            value=f * 1.5 + random.uniform(0.5, 3), limit=f * 1.5, unit="N")
                continue
            self.pass_done += 1
            self.flat_prog = 0.0
        self.force = 0.0
        self.height = PROBE_START_H
        self.tool = "반납 중"
        self.action = "평탄화 판 반납"
        yield from self.wait(1.2)
        self.gripper_closed = False
        self.tool = "보관"

    # ③ 블록 설치
    def place_units(self):
        """12-28 chan (사용자 "task_sim도 실제처럼 3장 묶음으로"): 놓는 순서대로 한 번에 놓을 칸 묶음.
        block_place_stock (stack:=triple) 과 같은 규칙: 같은 인도·같은 가로 줄에 남은 칸이 3개면 3장 한 번에,
        세로 칸은 한 장, 가로 줄에 남은 칸이 3개가 아니면 (이어서 하기 등) 한 장씩. 패턴 배치가 없으면 한 장씩."""
        order = P.plan_order(self.plan)
        blocks = P.plan_blocks(self.plan)
        left = [i for i in order if self.cells[i] not in (P.CELL_DONE, P.CELL_SKIP)]
        units, used = [], set()
        for i in left:
            if i in used:
                continue
            b = blocks[i] if blocks else None
            if b is None or b["dir"] != "H":
                unit = [i]
            else:
                row = [k for k in left if k not in used and blocks[k]["dir"] == "H"
                       and (blocks[k]["area"], round(blocks[k]["x"])) == (b["area"], round(b["x"]))]
                unit = row if len(row) == 3 else [i]
            used.update(unit)
            units.append(unit)
        return units

    def stage_place(self):
        t = self.calib["block_t"]
        no_of = {idx: k + 1 for k, idx in enumerate(P.plan_order(self.plan))}
        for unit in self.place_units():
            n = len(unit)
            what = f"{'·'.join(str(no_of[i]) for i in unit)}번 칸" + (" (가로 3장 한 번에)" if n == 3 else "")
            while True:                                 # 한 번에 집을 장수만큼 적재대에 있어야 함
                if sum(c for c in self.counts if c) < n:
                    need = self.need_blocks()
                    yield from self.raise_alarm(
                        "NO_STOCK", "적재대가 비었습니다. 로봇 정지 상태에서 블록을 채운 뒤 [보충 후 재측정]",
                        ["remeasure"], value=0, limit=need, unit="개")
                    self.stock_true = self.fill_stock(need + 2, self.stock_true)
                    for i in range(len(self.stock_true)):
                        self.stock_cur = i
                        self.action = f"적재대 {i + 1}번 기둥 재측정"
                        yield from self.probe(self.stock_true[i] * t)
                        self.heights[i] = round(max(0.0, self.stock_true[i] * t + random.gauss(0, 0.15)), 1)
                        self.counts[i] = self.stock_true[i]
                        self.slot_fail[i] = False
                    self.stock_cur = -1
                    continue
                break

            self.place_cur = unit[0]                    # 작업 노드처럼 묶음의 첫 칸 (HMI 는 작업 중 칸 전부를 깜빡임)
            for i in unit:
                self.cells[i] = P.CELL_DOING
            slot = self.next_slot()
            self.stock_cur = slot
            self.phase = "집기"
            self.action = f"{what}: 적재대에서 집기"
            yield from self.wait(1.2)
            self.gripper_closed = True
            for _ in range(n):                          # 집은 장수만큼 차감 (SR-F05)
                sl = self.next_slot()
                self.stock_true[sl] -= 1
                self.counts[sl] -= 1
                self.heights[sl] = round(self.counts[sl] * t, 1)
                self.pick_next = (sl + 1) % len(self.counts)
            self.stock_cur = -1
            if self.chance(0.02):                       # 이동 전 좌표 검사 실패 (E10): 움직이지 않음
                x = random.choice([float("nan"), WORK_X_MM[1] + random.uniform(20, 80)])
                yield from self.raise_alarm(
                    "TARGET_INVALID", f"{what} 목표 좌표 이상 (x = {x:.1f} mm, 작업 영역 {WORK_X_MM[0]:.0f}~"
                    f"{WORK_X_MM[1]:.0f} mm). 이동하지 않았습니다. 계획·보정 값을 확인하세요", [], cell=no_of[unit[0]])
            self.phase = "이동"
            self.action = f"{what}: 설치 위치로 이동"
            yield from self.wait(1.0)
            while True:
                self.phase = "내려놓기"
                self.action = f"{what}: 내려놓기"
                yield from self.wait(0.8, lambda x: setattr(self, "height", 30.0 * (1 - x) + t))
                self.phase = "누르기"
                self.action = f"{what}: 밀착 (힘 제어)"
                self.force_limit = PLACE_LIMIT_N
                bad = self.chance(0.10)
                peak = PLACE_LIMIT_N + random.uniform(0.5, 3.0)

                def press(x):
                    self.force = (min(peak, 45 * x * x) if bad else 12 * math.sin(math.pi * x)) \
                        + random.uniform(-0.6, 0.6)
                yield from self.wait(1.2 if not bad else 0.9, press)
                if bad:
                    for i in unit:
                        self.cells[i] = P.CELL_FAIL
                    self.fail += n
                    act = yield from self.raise_alarm(
                        "INSERT_FAIL", f"{what} 밀착 반력 {peak:.1f} N > 한계 {PLACE_LIMIT_N:.0f} N (옆 블록과 간섭)",
                        ["retry", "skip"], cell=no_of[unit[0]], value=peak, limit=PLACE_LIMIT_N, unit="N")
                    if act == "skip":
                        for i in unit:
                            self.cells[i] = P.CELL_SKIP
                        self.skip += n
                        self.gripper_closed = False
                        break
                    for i in unit:
                        self.cells[i] = P.CELL_DOING
                    continue
                for i in unit:                          # 묶음은 한꺼번에 완료 (작업 노드 do_unit 과 같음)
                    self.cells[i] = P.CELL_DONE
                self.ok += n
                self.gripper_closed = False
                break
            self.force, self.phase, self.height = 0.0, "", PROBE_START_H
        self.place_cur = -1

    # ④ 단차 검사
    def stage_inspect(self):
        t, tol = self.calib["block_t"], self.plan["tol"]
        for k, idx in enumerate(P.plan_order(self.plan)):
            no = k + 1
            if self.cells[idx] != P.CELL_DONE:              # 실패·건너뜀으로 빈 칸 = 미설치 (SR-F13)
                self.judge[idx] = P.J_NOT_INST
                continue
            if self.judge[idx] in (P.J_PASS, P.J_ACCEPT, P.J_MEAS_FAIL):
                continue
            self.insp_cur = idx
            dz = random.gauss(0, tol * 0.3)
            if self.chance(0.12):
                dz = random.choice([-1, 1]) * random.uniform(tol * 1.4, tol * 2.5)
            while True:
                self.action = f"{no}번 칸 윗면 높이 측정"
                if self.chance(0.03):                      # 접촉 실패 → 측정 실패 (합격으로 기록하지 않음)
                    yield from self.probe(-5.0, contact=False)
                    act = yield from self.raise_alarm(
                        "PROBE_TIMEOUT", f"{no}번 칸 윗면: 측정 시간 안에 접촉 없음", ["retry", "skip"],
                        cell=no, value=PROBE_TIMEOUT_S, limit=PROBE_TIMEOUT_S, unit="s")
                    if act == "skip":
                        self.judge[idx] = P.J_MEAS_FAIL
                        self.dz[idx] = None
                        break
                    continue
                yield from self.probe(t + dz)
                self.dz[idx] = round(dz, 2)
                if abs(dz) <= tol:
                    self.judge[idx] = P.J_PASS
                    break
                self.judge[idx] = P.J_FAIL
                act = yield from self.raise_alarm(
                    "STEP_FAIL", f"{no}번 칸 단차 {dz:+.2f} mm (허용 ±{tol:.1f} mm)",
                    ["repress", "replace", "accept"], cell=no, value=dz, limit=tol, unit="mm")
                if act == "accept":                         # 자동 합격과 구분해 기록 (SR-F12)
                    self.judge[idx] = P.J_ACCEPT
                    break
                if act == "repress":
                    self.action = f"{no}번 칸 다시 눌러 넣기"
                    self.force_limit = PLACE_LIMIT_N
                    yield from self.wait(1.2, lambda x: setattr(self, "force", 15 * math.sin(math.pi * x)))
                    dz = dz * 0.25 if dz > 0 else dz * 0.9      # 튀어나온 건 눌리고, 꺼진 건 그대로
                else:
                    self.action = f"{no}번 칸 빼고 다시 설치"
                    yield from self.wait(3.0)
                    dz = random.gauss(0, tol * 0.3)
        self.insp_cur = -1
        self.force = 0.0

    # ------------------------------------------------------------------ 발행
    def resume_point(self):
        """정지 후 [시작]하면 이어서 할 단계·칸 (SR-F14)."""
        if not self.plan or self.state not in (P.STOPPED, P.PAUSED, P.ALARM):
            return None
        st = next((i for i, s in enumerate(self.stage_st) if s != P.S_DONE), None)
        if st is None:
            return None
        cell = None
        if st == 2:
            cell = next((k + 1 for k, i in enumerate(P.plan_order(self.plan))
                         if self.cells[i] not in (P.CELL_DONE, P.CELL_SKIP)), None)
        return {"stage": st, "cell": cell}

    def publish(self):
        msg = String()
        n_slot = len(self.heights)
        msg.data = json.dumps({
            "state": self.state, "stage": self.stage, "stage_st": self.stage_st, "action": self.action,
            "calib": self.calib, "plan": self.plan, "plan_result": self.plan_result,
            "stock": {"rows": self.stock_rows, "cols": self.stock_cols, "heights": self.heights,
                      "counts": self.counts, "current": self.stock_cur, "need": self.need_blocks(),
                      "measured": [self.heights[i] is not None for i in range(n_slot)],
                      "failed": self.slot_fail, "measuring": self.stock_cur >= 0 and self.stage == 0,
                      "max_stack": self.max_stack or 3, "next": self.next_slot() if self.stage == 2 or   # max_stack: HMI 그림 기준 높이 (더 쌓이면 그림이 그만큼 늘어남)
                      (self.stage_st[1] == P.S_DONE and self.stage_st[2] != P.S_DONE) else None},
            "flat": dict({"pass_done": self.pass_done,      # 12-23 chan: passes = 인도 전체 합 (scraper_node 와 같게)
                          "passes": self.plan["passes"] * len(P.plan_areas(self.plan)) if self.plan else 0,
                          "progress": round(self.flat_prog, 3), "tool": self.tool,
                          "mode": (self.plan or {}).get("flat_mode", "fast")},
                         **({k: self.flat_x.get(k) for k in ("passes", "phase", "step", "steps", "before_sd", "predict_sd", "after_sd")}
                            if (self.plan or {}).get("flat_mode") == "precise" else {})),
            "place": {"cells": self.cells, "current": self.place_cur, "phase": self.phase},
            "inspect": {"dz": self.dz, "judge": self.judge, "current": self.insp_cur},
            "force": round(self.force, 2), "force_limit": self.force_limit,
            "force_warn": round(self.force_limit * P.FORCE_WARN_RATIO, 1), "height": round(self.height, 1),
            "alarm": self.alarm, "ok": self.ok, "fail": self.fail, "skip": self.skip,
            "robot_state": {P.RUNNING: "MOVING", P.CALIB: "MOVING", P.ESTOP: "EMERGENCY_STOP"}.get(
                self.state, "MOVING" if self.manual else "STANDBY"),
            "speed_pct": self.speed_pct, "gripper_closed": self.gripper_closed,
            "resume": self.resume_point(), "config_error": self.config_error,
            "sim": True,     # 12-28 chan: 가상 작업 노드 표시 (HMI 가 ETA 모델을 실기 값으로 저장하지 않게)
        }, ensure_ascii=False)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PavingTaskSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
