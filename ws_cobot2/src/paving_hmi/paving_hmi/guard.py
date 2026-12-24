"""사전 차단 감시 (UI 안에서 실행).

두산 컨트롤러의 충돌 판정 / 안전 정지 / 복구 모드가 걸리기 전에, 우리가 정한 더 낮은 임계에서 먼저 멈춘다.

  20 Hz 로 읽는 값 (두산 ROS 서비스, /dsr01/dsr_controller2/...)
    aux_control/get_tool_force       툴 끝 힘 [N]          → 크기 √(Fx²+Fy²+Fz²)
    aux_control/get_external_torque  관절별 외력 토크 [Nm] → 가장 큰 관절 값
    system/get_robot_state           로봇 상태 (1 STANDBY, 2 MOVING, 5 SAFE_STOP ...)

  /dsr01/joint_states 로 받는 관절 각도 [°] 와 그 변화로 계산한 각속도 [°/s]
    각도: 정지 안 함 (12-16 사용자 "관절한계만" 뺌: 두산이 관절 각도 한계를 이미 막음). 화면에 여유만 표시
    각속도: 한계 MARGIN_VEL 전에서 정지

  임계를 넘으면 motion/move_stop(DR_QSTOP) 을 부르고 '정지함' 으로 잠근다 (재무장 전까지 다시 안 부름).
  로봇이 이미 안전 정지 상태면 알리고, system/set_robot_control 로 해제할 수 있게 한다.

주의: UI 가 꺼지거나 멈추면 감시도 멈춘다. 최종 안전장치는 물리 비상정지와 두산 안전 기능이다.
가상(에뮬레이터)에서는 힘이 항상 0 이라서, 검증할 때는 test_force / test_torque 로 가짜 값을 더한다.
"""

import math
import time

try:
    from dsr_msgs2.srv import GetCurrentPosx, GetExternalTorque, GetRobotState, GetToolForce, MoveStop, SetRobotControl
    HAVE_DSR = True
except ImportError:          # 두산 패키지가 없는 PC 에서도 UI 는 뜨게
    HAVE_DSR = False

SRV_PREFIX = "/dsr01/dsr_controller2/"

ROBOT_STATE = {
    0: "INITIALIZING", 1: "STANDBY", 2: "MOVING", 3: "SAFE_OFF", 4: "TEACHING", 5: "SAFE_STOP",
    6: "EMERGENCY_STOP", 7: "HOMING", 8: "RECOVERY", 9: "SAFE_STOP2", 10: "SAFE_OFF2", 15: "NOT_READY",
}
FAULT_STATES = {3, 5, 6, 8, 9, 10}        # 두산이 이미 멈춘 상태
DR_QSTOP = 1                              # 급정지 (서보는 유지)
CONTROL_RESET_SAFE_STOP = 2
CONTROL_RESET_SAFE_OFF = 3

# 실습 로봇 티치 펜던트 Robot Limits (2026-12-11 확인)
#   TCP 힘: 일반 96 N / 감속 48 N, 충돌 민감도 60
#   조인트 각도: J1 ±360, J2 ±95, J3 ±135, J4 ±360, J5 ±135, J6 ±360 [°] (허용치 ±3°)
#   조인트 각속도: J1 150, J2 150, J3 180, J4~J6 225 [°/s] (허용치 10 °/s)
DEFAULT_FORCE_STOP = 80.0                 # [N]  12-24 chan (사용자 "전부 80으로 맞춰"): 40 -> 80. 두산 일반 한계 96 N 보다 낮음 (감속 모드 48 N 보다는 높음)
DEFAULT_TORQUE_STOP = 80.0                # [Nm] 관절 외력 (몸통이 어딘가에 닿음). 12-16 20 -> 60 (다짐판 두드림 때 20.9 Nm 로 멈췄음), 12-24 사용자 "전부 80으로" 60 -> 80
JOINT_ANGLE_LIMIT = [360.0, 95.0, 135.0, 360.0, 135.0, 360.0]   # [°]
JOINT_VEL_LIMIT = [150.0, 150.0, 180.0, 225.0, 225.0, 225.0]    # [°/s]
MARGIN_DEG = 2.5                          # 각도 한계 2.5° 전 = 화면 '각도 여유' 기준 (12-16: 정지는 뺌, 관절 조작 창 범위에도 씀)
MARGIN_VEL = 5.0                          # 각속도 한계 5 °/s 전에서 정지
REARM_GRACE = 0.5                         # 재무장 직후 관절 판정을 쉬는 시간 (급정지 후 밀림) [s]
VEL_WINDOW = 0.05                         # 각속도 계산 간격 [s]
# 12-16 (준혁 힘로그_2026-12-16: ② 동안 DB 힘이 17.5 분 한 값): 답이 한 번 사라지면 _busy 가 안 풀려 그 뒤로 영영 안 읽었음.
#   이 시간 안에 답이 없으면 그 요청은 버리고 다시 보냄. 힘 값도 이보다 오래되면 안전 판단·기록에 안 씀
REQ_TIMEOUT = 1.0                         # [s]
# 12-23 chan (통신: 노드가 죽던 문제): 두산 컨트롤러는 동기 이동(movel) 동안 다른 서비스에 답하지 않고 쌓아 둠.
#   1 s 마다 다시 보내면 30 s 긁기 한 번에 요청이 90개 쌓이고, 이동이 끝나면 그걸 먼저 처리하느라 작업 노드의 위치 요청이 늦어짐
#   → 답이 계속 없으면 다시 보내는 간격을 1 → 2 → 4 → 8 s 로 늘림 (답이 오면 다시 1 s)
REQ_TIMEOUT_MAX = 8.0                     # [s]
FORCE_FRESH = 1.0                         # [s]
# 12-16 사용자 "힘 계측할 때 그냥 실시간으로 띄우고 늦게 들어온 값은 버리자": 보낸 뒤 이보다 늦게 온 힘·외력 답은 버림
#   (동기 이동 중 두산이 늦게 답한 값 = 지난 힘). 화면은 force_stale 로 "값 지연" 0 N
LATE_S = 0.3                              # [s]
# 다짐판 누르기(40 N, 12-15 실기 최대 42~46 N) 동안의 정지 기준. 12-16 60 N → 12-18 80 N. 12-24 부터 평소 기준도 80 N 이라 같음
FORCE_START = 1.5                         # [s] 12-23 chan (리뷰 8): 힘 측정을 켠 뒤 이 시간 안에 첫 값이 와야 함
STATE_FRESH = 1.0                         # [s] 로봇 상태 값이 이보다 오래되면 '응답 없음'
TAMP_PRESS_FORCE_STOP = 80.0              # [N] 12-18 60 → 80 (다지기 abort_force_n 80 과 같게). 두산 일반 한계 96 N 보다 낮음


class Guard:
    def __init__(self, node, prefix=SRV_PREFIX):
        self.node = node
        self.available = HAVE_DSR
        # 2026-12-14: 툴 힘·관절 외력은 작업 중(RUNNING)일 때만 읽음. 아닐 때는 로봇 상태만 읽어 두산 요청을 1/3 로 줄임
        self.force_on = True
        self.enabled = True
        self.force_stop = DEFAULT_FORCE_STOP
        self.torque_stop = DEFAULT_TORQUE_STOP
        self.force = self.torque = None
        self.force_vec, self.t_force = None, 0.0
        self.t_torque = self.t_state = 0.0      # 12-23 chan (리뷰 8): 값마다 받은 시각 (상태만 와도 '연결됨'이던 것)
        self.t_on = 0.0                         # 힘 측정을 켠 시각 (첫 값이 안 오는 것도 지연으로)
        self.gen = 0                            # 측정 세션 번호. 끄고 켜기 전 요청의 늦은 답은 버림
        self.stop_fut, self.stop_ok = None, None   # 12-23 chan (리뷰 5): 급정지 요청 결과 (보냄 ≠ 멈춤)   # 툴 힘 [Fx, Fy, Fz] 원래 값과 받은 시각 (HMI 힘 그래프용, 2026-12-14)
        # 기록용 (2026-12-14, DB 성능 지표): 관절별 외력 [Nm]. jts·tcp 는 읽지 않아 항상 None
        self.ext_torque = self.jts = self.tcp = None
        self.want_tcp, self.t_tcp, self.t_want = False, 0.0, 0.0      # 12-24 chan: AR 화면용 TCP (t_want = 켠 시각)
        self._t_extra = 0.0
        self.torque_joint = -1
        self.state = None
        self.t_data = 0.0
        self.tripped = None                # {"reason", "value", "limit", "time"}
        self.events = []                   # 메인 창이 꺼내 가는 이벤트 [(종류, 내용)]
        self.joint = None                  # 관절 각도 [°]
        self.jvel = None                   # 관절 각속도 [°/s]
        self._jprev = None                 # (시각, 각도) 각속도 계산용
        self._grace_until = 0.0
        self.angle_stop = [l - MARGIN_DEG for l in JOINT_ANGLE_LIMIT]
        self.vel_stop = [l - MARGIN_VEL for l in JOINT_VEL_LIMIT]
        self.test_force = 0.0              # 가상 검증용 가짜 힘 [N]
        self.test_torque = 0.0
        self._busy = {}                    # 서비스 이름 → (보낸 시각, future)  (12-16: 시간 제한)
        self._wait = {}                    # 12-23 chan: 서비스 이름 → 지금 다시 보내기까지 기다리는 시간 [s] (답이 없으면 늘어남)
        self.late = {}                     # 서비스 이름 → LATE_S 넘게 늦어 버린 답 수 (12-16)
        self.pressing = False              # 12-16: 다짐판 누르는 중 (hmi_main 이 /paving/tamp_status 로 정함) → 정지 기준 TAMP_PRESS_FORCE_STOP (80 N)
        self.lost = {}                     # 서비스 이름 → 답 없이 버린 요청 수 (12-16, 진단용)
        if not HAVE_DSR:
            return
        c = node.create_client
        self.cli = {
            "force": (c(GetToolForce, prefix + "aux_control/get_tool_force"), lambda: GetToolForce.Request(ref=0)),
            "torque": (c(GetExternalTorque, prefix + "aux_control/get_external_torque"), GetExternalTorque.Request),
            "state": (c(GetRobotState, prefix + "system/get_robot_state"), GetRobotState.Request),
        }
        # 기록용 관절 토크 센서·TCP 읽기는 뺐다 (2026-12-14 c33a971 에 넣었다가 같은 날 제거: 실기에서 작업 노드가
        # 시작 직후 죽는 문제(exit -6)를 보는 동안 컨트롤러에 새로 더한 요청을 없앰). 다시 넣으려면 READ 기록 참고.
        # 12-24 chan: AR 화면(ar_view)이 보일 때만 TCP 를 10 Hz 로 읽음 (want_tcp). 평소에는 요청 안 늘림
        self.cli_extra = {"tcp": (c(GetCurrentPosx, prefix + "aux_control/get_current_posx"),
                                  lambda: GetCurrentPosx.Request(ref=0))}
        self.cli_stop = c(MoveStop, prefix + "motion/move_stop")
        self.cli_ctrl = c(SetRobotControl, prefix + "system/set_robot_control")

    # ------------------------------------------------------------------ 읽기
    def connected(self):
        return time.time() - self.t_state < STATE_FRESH      # 12-23 chan: 로봇 상태 값 기준

    def force_stale(self, limit=0.3):
        """관절 값은 들어오는데 힘/외력 값만 limit 초 넘게 안 들어옴 (동기 이동 중이면 두산이 답을 안 함).
        12-16: 힘 시각(t_force)으로 판단. 전엔 아무 값(t_data, 로봇 상태 포함) 시각이라 상태만 오면 힘이 멈춰도 '정상'이었음"""
        joint_alive = self._jprev is not None and time.time() - self._jprev[0] < 0.5
        return joint_alive and self.force_on and self._stale(self.t_force, limit)

    def torque_stale(self, limit=0.3):
        """12-23 chan (리뷰 8): 외력도 같은 기준."""
        joint_alive = self._jprev is not None and time.time() - self._jprev[0] < 0.5
        return joint_alive and self.force_on and self._stale(self.t_torque, limit)

    def _stale(self, t, limit):
        now = time.time()
        if t > 0:
            return now - t > limit
        return self.t_on > 0 and now - self.t_on > FORCE_START       # 켠 뒤 한 번도 안 옴

    def state_text(self):
        return ROBOT_STATE.get(self.state, "-") if self.state is not None else "-"

    def is_fault(self):
        return self.state in FAULT_STATES

    def poll(self):
        """주기적으로 부른다. 앞의 요청이 끝난 서비스만 다시 요청 (막히지 않음)."""
        if not self.available:
            return
        items = list(self.cli.items())
        if self.cli_extra and self.want_tcp and time.time() - self._t_extra >= 0.1:    # 12-24: AR 보일 때만
            self._t_extra = time.time()
            items += list(self.cli_extra.items())
        if not self.force_on:                                  # 작업 중이 아니면 힘·외력은 안 읽음
            items = [kv for kv in items if kv[0] not in ("force", "torque")]
        now = time.time()
        for key, (cli, req) in items:
            b = self._busy.get(key)
            if b is not None:
                if now - b[0] < self._wait.get(key, REQ_TIMEOUT):
                    continue
                self._wait[key] = min(self._wait.get(key, REQ_TIMEOUT) * 2, REQ_TIMEOUT_MAX)   # 12-23 chan
                # 12-16: 답이 REQ_TIMEOUT 넘게 없음 → 버리고 다시 보냄 (전엔 여기서 영영 멈춤)
                try:
                    cli.remove_pending_request(b[1])
                except Exception:      # noqa: BLE001  rclpy 버전에 없거나 이미 끝남
                    pass
                self._busy.pop(key, None)
                self.lost[key] = self.lost.get(key, 0) + 1
                if self.lost[key] in (1, 10, 100) or self.lost[key] % 1000 == 0:
                    self.events.append(("lost", f"{key} 답 없음 {self.lost[key]}번째 → 다시 요청"))
            if not cli.service_is_ready():
                continue
            fut = cli.call_async(req())
            self._busy[key] = (now, fut, self.gen)
            fut.add_done_callback(lambda f, k=key: self._on_result(k, f))

    def force_fresh(self):
        """12-16: 툴 힘이 FORCE_FRESH 초 안에 들어온 값인가 (멈춘 값을 힘으로 쓰지 않게)."""
        return self.force_vec is not None and time.time() - self.t_force < FORCE_FRESH

    def _on_result(self, key, fut):
        b = self._busy.get(key)
        if b is None or b[1] is not fut:           # 12-16: 버린 요청의 늦은 답 → 무시 (새 요청 표시도 안 지움)
            return
        self._busy.pop(key, None)
        self._wait.pop(key, None)                  # 12-23 chan: 답이 왔으니 다시 1 s
        if key in ("force", "torque") and time.time() - b[0] > LATE_S:   # 12-16: 늦게 온 힘은 지난 값 → 버림
            self.late[key] = self.late.get(key, 0) + 1
            return
        try:
            r = fut.result()
        except Exception:      # noqa: BLE001  서비스가 죽어도 UI 는 계속
            return
        if r is None or not r.success:
            return
        if key in ("force", "torque") and (not self.force_on or b[2] != self.gen):   # 끄기 전(지난 세션) 요청의 늦은 답
            return
        if key in ("jts", "tcp"):               # 기록·AR 용 값은 연결 판단·안전 판단에 안 씀
            # 12-24 chan (Codex AR_VIEW_REVIEW P0): 키가 "posx" 로 남아 있어 TCP 답이 아래 로봇 상태 처리로 들어갔음
            if key == "tcp" and (not self.want_tcp or b[0] < self.t_want):   # AR 끈 뒤 / 다시 켜기 전 요청의 늦은 답
                return
            self._on_extra(key, r)
            return
        self.t_data = time.time()
        if key == "force":
            f = r.tool_force
            self.force_vec, self.t_force = [float(f[0]), float(f[1]), float(f[2])], time.time()
            self.force = math.sqrt(f[0] ** 2 + f[1] ** 2 + f[2] ** 2) + self.test_force
        elif key == "torque":
            t = [abs(x) for x in r.ext_torque]
            self.torque_joint = max(range(6), key=lambda i: t[i])
            self.torque = t[self.torque_joint] + self.test_torque
            self.ext_torque = [float(x) for x in r.ext_torque]
            self.t_torque = time.time()
        else:
            self.t_state = time.time()
            prev, self.state = self.state, r.robot_state
            if self.state in FAULT_STATES and prev not in FAULT_STATES:
                self.events.append(("fault", self.state_text()))
            elif prev in FAULT_STATES and self.state not in FAULT_STATES:
                self.events.append(("fault_clear", self.state_text()))
        self.check()

    def _on_extra(self, key, r):
        if key == "jts":
            self.jts = [float(x) for x in r.jts]
        elif r.task_pos_info and len(r.task_pos_info[0].data) >= 6:
            v = [float(x) for x in r.task_pos_info[0].data[:6]]
            if all(math.isfinite(x) for x in v):
                self.tcp, self.t_tcp = v, time.time()

    def on_joint(self, deg, t=None):
        """관절 각도 [°] 를 받을 때마다 부른다 (HMI 의 joint_states 콜백)."""
        t = time.time() if t is None else t
        if self._jprev is None:
            self._jprev = (t, deg)
        elif t - self._jprev[0] >= VEL_WINDOW:
            dt = t - self._jprev[0]
            self.jvel = [(a - b) / dt for a, b in zip(deg, self._jprev[1])]
            self._jprev = (t, deg)
        self.joint = deg
        self.check_joint()

    def angle_margin(self):
        """(관절 번호, 정지선까지 남은 각도) 중 가장 작은 것."""
        if not self.joint:
            return None
        m = [(i, self.angle_stop[i] - abs(q)) for i, q in enumerate(self.joint)]
        return min(m, key=lambda x: x[1])

    def vel_max(self):
        """(관절 번호, |각속도|, 정지선) 중 정지선 대비 가장 큰 것."""
        if not self.jvel:
            return None
        i = max(range(6), key=lambda k: abs(self.jvel[k]) / self.vel_stop[k])
        return i, abs(self.jvel[i]), self.vel_stop[i]

    def check_joint(self):
        if not self.enabled or self.tripped or self.is_fault() or not self.joint or not self.jvel:
            return
        if time.time() < self._grace_until:
            return
        for i, v in enumerate(self.jvel):
            if abs(v) > self.vel_stop[i]:
                self.trip(f"J{i + 1} 각속도", abs(v), self.vel_stop[i], "°/s")
                return
            # 12-16: 관절 각도 한계 정지 뺌 (두산 제어기가 이미 막음). angle_stop 은 화면 '각도 여유' 표시용으로만 남김

    # ------------------------------------------------------------------ 판단
    def check(self):
        if not self.enabled or self.tripped or self.is_fault():
            return
        stop = max(self.force_stop, TAMP_PRESS_FORCE_STOP) if self.pressing else self.force_stop
        if self.force is not None and self.force_fresh() and self.force > stop:   # 12-16: 멈춘 값으로는 판단 안 함
            self.trip("툴 힘" + (" (다짐판 누르는 중)" if self.pressing else ""), self.force, stop, "N")
        elif self.torque is not None and self.torque_fresh() and self.torque > self.torque_stop:
            self.trip(f"관절 {self.torque_joint + 1} 외력", self.torque, self.torque_stop, "Nm")

    def torque_fresh(self):
        return self.torque is not None and time.time() - self.t_torque < FORCE_FRESH

    def set_force_on(self, on):
        """툴 힘·관절 외력 읽기 켜고 끄기 (작업 중일 때만 켬, 2026-12-14). 끌 때는 옛 값을 지움.
        12-23 chan (리뷰 8): 켤 때마다 세션 번호를 올리고 시각을 지움 → 첫 값이 FORCE_START 안에 안 오면 지연으로 봄."""
        self.force_on = bool(on)
        self.gen += 1
        self.force = self.torque = self.force_vec = self.ext_torque = None
        self.t_force = self.t_torque = 0.0
        self.t_on = time.time() if on else 0.0

    def stop_robot(self):
        """두산 급정지 요청 (HMI 종료 때, 2026-12-14). 보냈으면 True. 12-23 chan (리뷰 5): 보냄 ≠ 멈춤 →
        결과는 stop_ok (None = 아직, True/False) 와 이벤트 ("stop_result", ok) 로 알림."""
        if self.available and self.cli_stop.service_is_ready():
            self._send_stop()
            return True
        self.events.append(("stop_result", False))
        return False

    def _send_stop(self):
        self.stop_ok = None
        self.stop_fut = self.cli_stop.call_async(MoveStop.Request(stop_mode=DR_QSTOP))

        def done(f):
            try:
                r = f.result()
                ok = bool(r is not None and getattr(r, "success", True))
            except Exception:      # noqa: BLE001
                ok = False
            self.stop_ok = ok
            self.events.append(("stop_result", ok))
        self.stop_fut.add_done_callback(done)

    def trip(self, reason, value, limit, unit):
        self.tripped = {"reason": reason, "value": value, "limit": limit, "unit": unit, "time": time.time()}
        sent = False
        if self.available and self.cli_stop.service_is_ready():
            self._send_stop()
            sent = True
        self.events.append(("trip", dict(self.tripped, sent=sent)))

    # ------------------------------------------------------------------ 조작
    def rearm(self):
        """정지 잠금을 푼다. 옛 값은 버리고, 새로 읽은 값이 여전히 임계를 넘으면 다시 멈춘다."""
        self.tripped = None
        self.force = self.torque = None
        self._grace_until = time.time() + REARM_GRACE

    def safe_reset(self):
        """두산 안전 정지 / 서보 꺼짐 해제. 원인을 없앤 뒤에만 누르게 한다."""
        if not (self.available and self.cli_ctrl.service_is_ready() and self.is_fault()):
            return False
        code = CONTROL_RESET_SAFE_STOP if self.state in (5, 9) else CONTROL_RESET_SAFE_OFF
        self.cli_ctrl.call_async(SetRobotControl.Request(robot_control=code))
        return True
