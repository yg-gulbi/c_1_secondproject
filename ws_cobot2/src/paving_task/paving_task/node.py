#!/usr/bin/env python3
"""HMI(paving_hmi)와 로봇 사이의 작업 노드. 형식은 paving_hmi/protocol.py 를 따른다.

  ros2 run paving_task paving_task                                  # 모의: 로봇에 아무 명령도 보내지 않음
  ros2 run paving_task paving_task --ros-args -p real_robot:=true   # 실제 로봇

하는 일: 계획 적용, ① 재고 측정, ③ 블록 설치, 일시정지·재개·정지·비상정지. 평탄화와 단차 검사는 하지 않는다.
"""
import json
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from paving_task import plan as PL
from paving_task import sequence as SQ
from paving_task.robots import Control, FakeRobot, RealRobot, Stopped

IDLE_LIKE = ("IDLE", "READY", "STOPPED", "DONE")
WAIT, DOING, DONE = 0, 1, 2
HEARTBEAT_TIMEOUT = 3.0


class PavingTask(Node):
    def __init__(self):
        super().__init__("paving_task")
        self.real = bool(self.declare_parameter("real_robot", False).value)
        self.need_hb = bool(self.declare_parameter("heartbeat", True).value)
        self.ctl, self.speed_pct = Control(), 100.0
        self.state, self.plan, self.plan_result, self.codes, self.blocks = "IDLE", None, None, {}, []
        self.alarm, self.alarm_id, self.choice, self.worker, self.manual = None, 0, None, None, False
        self.last_hb, self.lock = None, threading.RLock()
        self.counts, self.heights, self.failed = [None] * 4, [None] * 4, [False] * 4
        self.reset()
        speed = lambda: self.speed_pct / 100.0
        g = ReentrantCallbackGroup()
        self.bot = RealRobot(self, g, self.ctl, speed) if self.real else FakeRobot(self.ctl, speed)
        self.bot_api()
        self.pub = self.create_publisher(String, "/paving/status", 10)
        self.create_subscription(String, "/paving/cmd", self.on_cmd, 10, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self.tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info("작업 노드 시작: " + ("실제 로봇" if self.real else "모의 (로봇에 명령 안 보냄)"))

    def reset(self):
        self.cells, self.done, self.cur, self.phase_txt = [0] * (len(self.blocks) or 12), set(), -1, ""
        self.stage, self.stage_st, self.action = -1, [WAIT] * 4, ""

    # ---- sequence 가 부르는 함수
    def bot_api(self):
        b = self.bot
        b.phase, b.ask, b.placed, b.report_stock = self.on_phase, self.ask, self.on_placed, self.on_stock
        b.prepare, b.finish = self.prepare, lambda: b.view(self.blocks[-1]["area"])

    def prepare(self, blocks):
        self.action = "맵이 비었는지 확인"
        self.bot.check_path(blocks)
        for area, code in self.codes.items():
            todo = [b for b in blocks if b["area"] == area]
            mine = [b for b in self.blocks if b["area"] == area]
            if not todo:
                continue
            n, got = self.bot.check_bed(area, todo, measure=len(todo) == len(mine))
            for k in range(self.blocks.index(todo[0]), self.blocks.index(todo[0]) + n):
                self.on_placed(k)                   # 노드를 다시 켰을 때: 순서대로 놓여 있는 블록은 건너뜀
            if n:
                self.get_logger().info(f"{PL.NAMES[area]}: 이미 놓인 {n}개는 건너뜀")
            if not got:
                continue
            ends, hi, lo = got                      # 그 인도의 첫 블록 전: 이번에 잰 벽에 맞춰 자리를 다시 계산
            new = PL.layout(code, area, ends)
            if hi and PL.center_lower(new, hi, lo) > 2.5:
                raise SQ.Alarm("TARGET_INVALID", f"{PL.NAMES[area]}의 앞뒤 벽이 옮겨진 것 같음. 위치를 다시 재야 함")
            for b, n in zip(mine, new):
                b.update(n)
            self.get_logger().info(f"{PL.NAMES[area]} 벽 X {ends[0]:.1f} ~ {ends[1]:.1f}")

    def on_phase(self, text, k=None):
        with self.lock:
            if k is not None:
                self.cur = k
                self.cells[self.order[k]] = DOING
            self.phase_txt = text
            self.action = f"{self.cur + 1}번 블록: {text}"

    def on_placed(self, k):
        with self.lock:
            self.done.add(k)
            self.cells[self.order[k]] = DONE

    def on_stock(self, slots):
        with self.lock:
            for i, r in enumerate(slots):
                self.failed[i] = not r["ok"]
                self.counts[i] = r["count"] if r["ok"] else None
                self.heights[i] = round(r["count"] * SQ.THICK, 1) if r["ok"] else None
        text = ", ".join(f"{r['slot']}번 " + (f"{r['count']}개" if r["ok"] else f"재확인({r['why']})")
                         + (" 불량" if r["defect"] else "") for r in slots)
        self.stock_txt = text
        self.get_logger().info("적재대: " + text)

    def ask(self, e):
        """알람을 띄우고 작업자가 고를 때까지 기다림."""
        self.raise_alarm(e)
        while self.choice is None:
            if self.ctl.stop.is_set():
                raise Stopped
            time.sleep(0.05)
        with self.lock:
            self.alarm, self.choice, self.state = None, None, "RUNNING"

    def raise_alarm(self, e):
        with self.lock:
            self.alarm_id += 1
            self.choice = None
            self.alarm = {"id": self.alarm_id, "code": e.code, "msg": e.msg, "actions": e.actions + ["stop"],
                          "cell": self.cur + 1 if self.cur >= 0 else None, "value": None, "limit": None, "unit": ""}
            self.state = "ALARM"
        self.get_logger().warning(f"[{e.code}] {e.msg}")

    # ---- 작업
    def begin(self, stage, fn, manual=False, hand_only=False):
        self.ctl.stop.clear()
        self.ctl.pause.clear()
        self.last_hb, self.manual, self.before = time.monotonic(), manual, self.state
        if not manual:
            self.state, self.stage = "RUNNING", stage
            self.stage_st[stage] = DOING
        self.worker = threading.Thread(target=self.run, args=(stage, fn, manual, hand_only), daemon=True)
        self.worker.start()

    def run(self, stage, fn, manual, hand_only=False):
        try:
            self.bot.start(hand_only=hand_only)
            fn()
            with self.lock:
                if not manual:
                    self.stage_st[stage] = DONE
                    self.state, self.stage = ("DONE" if stage == 2 else "READY" if self.plan else "IDLE"), -1
                    self.action = "블록 설치 끝" if stage == 2 else "재고: " + self.stock_txt
        except Stopped:
            self.stopped(stage)
        except Exception as e:                       # noqa: BLE001  무엇이든 로봇을 세우고 알람
            if not isinstance(e, SQ.Alarm):
                self.get_logger().error(repr(e))
                # 12-23 chan: 파이썬 예외가 로봇 오류(E08)로 보여서 현장에서 구분이 안 됐음 → 프로그램 오류로 따로
                e = SQ.Alarm("SW_ERROR", f"프로그램 오류 (로봇 이상 아님, 작업 노드 로그 확인): {e!r}")
            self.bot.halt()
            if self.state == "ESTOP" or self.ctl.stop.is_set():
                # 12-23 chan: 비상정지·정지로 로봇이 멈춰서 난 예외("목표에 도착하지 못함" 등)가 E07 알람을 덮고
                #   stopped() 가 ESTOP 을 STOPPED 로 풀어 [비상정지 해제] 없이 다시 시작할 수 있었음 → 덮지 않음
                self.get_logger().warning(f"정지 중 난 예외 (알람으로 안 띄움): [{e.code}] {e.msg}")
                self.stopped(stage)
                return
            e.actions = []
            self.raise_alarm(e)
            while not self.ctl.stop.is_set():
                time.sleep(0.05)
            self.stopped(stage)
        finally:
            self.manual, self.cur, self.phase_txt = False, -1, ""

    def stopped(self, stage):
        with self.lock:
            if self.state != "ESTOP":
                self.state = "STOPPED" if self.plan else "IDLE"
                self.alarm = None
            if stage is not None and stage >= 0:
                self.stage_st[stage] = WAIT
            self.cells = [WAIT if c == DOING else c for c in self.cells]
            self.stage, self.action = -1, "정지됨"

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    # ---- 명령
    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
            cmd = c.get("cmd")
        except (ValueError, AttributeError):
            return
        if cmd == "heartbeat":
            self.last_hb = time.monotonic()
            return
        self.get_logger().info(f"명령: {cmd} {c.get('command', c.get('name', c.get('stage', '')))}")
        if cmd in ("stop", "estop", "robot_disconnected", "robot_fault", "robot_error", "guard_stop"):
            self.halt(cmd, c.get("msg", ""))
        elif cmd == "reset" and self.state == "ESTOP" and not self.busy():
            self.alarm, self.state = None, "STOPPED" if self.plan else "IDLE"
        elif cmd == "pause" and self.state == "RUNNING":
            self.ctl.pause.set()
            self.state, self.action = "PAUSED", "일시정지"
        elif cmd == "resume" and self.state == "PAUSED":
            self.last_hb = time.monotonic()
            self.state = "RUNNING"
            if self.alarm and self.alarm.get("code") == "HMI_LINK":      # 12-23 chan: E14 알람은 재개하면 지움
                self.alarm = None
            self.ctl.pause.clear()
        elif cmd == "action" and "id" in c and self.alarm and c["id"] != self.alarm.get("id"):
            # 12-23 chan (리뷰 4): 오래된 팝업의 같은 이름 버튼이 새 알람에 적용되지 않게 알람 번호 확인
            self.get_logger().warning(f"지난 알람({c['id']})에 대한 답이라 무시 (지금 알람 {self.alarm.get('id')})")
        elif cmd == "action" and self.state == "ALARM" and self.alarm and c.get("name") in self.alarm["actions"]:
            if c["name"] == "stop":
                self.ctl.stop.set()
            else:
                self.last_hb, self.choice = time.monotonic(), c["name"]
        elif cmd == "control" and c.get("command") == "set_speed":
            try:
                self.speed_pct = min(100.0, max(1.0, float(c.get("value"))))
            except (TypeError, ValueError):
                pass
        elif self.busy() or self.state not in IDLE_LIKE:
            self.get_logger().warning(f"지금 상태({self.state})에서는 받을 수 없음: {cmd}")
            if cmd == "plan":       # 12-23 chan (리뷰 3): 거절도 답을 줌 (HMI 는 답을 보고 시작함)
                self.plan_result = {"accepted": False, "msg": f"지금 상태({self.state})에서는 계획을 바꿀 수 없음",
                                    "need": 0, "req": c.get("req")}
        elif cmd == "plan":
            self.apply(c)
            if self.plan_result is not None:    # 12-23 chan (리뷰 2·3): HMI 요청 번호를 돌려줌
                self.plan_result["req"] = c.get("req")
        elif cmd == "run_stage" and c.get("stage") == 0 or cmd == "control" and c.get("command") == "stock_measure":
            self.begin(0, lambda: SQ.scan(self.bot))
        elif cmd == "run_stage" and c.get("stage") == 2 or cmd in ("start", "resume"):
            steps = (self.plan or {}).get("steps") or [True] * 4
            if not self.plan:
                self.action = "시공 계획을 먼저 적용하세요"
            elif cmd != "run_stage" and (steps[1] or steps[3] or not steps[2]):
                self.action = "아직 평탄화·단차 검사는 연결되지 않음. 계획에서 끄거나 [③ 블록 설치]를 누르세요"
            else:
                if len(self.done) == len(self.blocks):             # 다 놓은 뒤 다시 누르면 처음부터. 맵이 비었는지는 카메라로 확인
                    self.reset()
                self.begin(2, lambda: SQ.install(self.bot, self.blocks, self.done))
        elif cmd == "control" and c.get("command") == "home":
            self.begin(None, self.bot.view, manual=True)
        elif cmd == "control" and c.get("command") in ("gripper_open", "gripper_close"):
            w = "close" if c["command"] == "gripper_close" else 95
            self.begin(None, lambda: self.bot.grip(w), manual=True, hand_only=True)
        else:
            self.action = f"아직 연결되지 않은 기능입니다 ({cmd})"
            self.get_logger().warning(self.action)

    def halt(self, cmd, why):
        self.ctl.stop.set()
        if self.real:
            threading.Thread(target=self.bot.halt, daemon=True).start()
        if cmd == "stop":
            return
        text = {"estop": "비상정지 버튼이 눌렸습니다", "guard_stop": "안전 감시가 멈춤", "robot_fault": "로봇 안전 정지",
                "robot_error": "로봇 오류", "robot_disconnected": "로봇 연결 끊김"}[cmd]
        with self.lock:
            self.alarm_id += 1
            self.state = "ESTOP"
            # 12-23 chan: 연결 끊김도 ROBOT_FAULT(E08)로 보내서 HMI 팝업(E09)과 알람 칸(E08)이 달랐음
            code = {"estop": "E-STOP", "robot_disconnected": "ROBOT_LINK"}.get(cmd, "ROBOT_FAULT")
            self.alarm = {"id": self.alarm_id, "code": code, "actions": [],
                          "msg": f"{text} {why}. 주변을 확인하고 [비상정지 해제]를 누르세요"}

    def apply(self, c):
        try:
            areas = PL.areas(c)
            codes = {a: PL.pattern_code(c, a) for a in areas}
        except (ValueError, TypeError) as e:
            self.plan_result = {"accepted": False, "msg": f"[E11 PLAN_INVALID] {e}", "need": 0}
            self.get_logger().warning(f"계획 거절: {e}")
            return
        keys = ("area", "rows", "cols", "pattern", "passes", "flat_force", "tol", "flat_mode", "patterns", "steps")
        self.plan = {k: c[k] for k in keys if c.get(k) is not None}
        self.plan.setdefault("area", "upper")
        self.plan.setdefault("rows", 4)
        self.plan.setdefault("cols", 3)
        self.codes, self.blocks = codes, [b for a in areas for b in PL.layout(codes[a], a)]
        self.order = PL.cell_order(self.plan["rows"], self.plan["cols"], len(areas))
        self.reset()
        self.state, self.plan_result = "READY", {"accepted": True, "need": len(self.blocks),
                                               "msg": f"계획 적용: {', '.join(PL.NAMES[a] for a in areas)}, 필요 블록 {len(self.blocks)}개"}

    # ---- 상태
    def tick(self):
        if self.need_hb and self.state == "RUNNING" and self.last_hb and time.monotonic() - self.last_hb > HEARTBEAT_TIMEOUT:
            self.ctl.pause.set()
            self.state, self.action = "PAUSED", "[E14] HMI 연결 끊김 → 일시정지"
            self.get_logger().warning(self.action)
            # 12-23 chan: 상태 문구로만 남아서 HMI 가 다시 붙어도 왜 멈췄는지 안 보였음 → 알람으로도 (재개하면 지움)
            with self.lock:
                self.alarm_id += 1
                self.alarm = {"id": self.alarm_id, "code": "HMI_LINK", "actions": [],
                              "msg": "HMI 연결이 3초 넘게 끊겨 일시정지했습니다. 주변을 확인하고 [재개]하세요"}
        if self.manual and self.need_hb and time.monotonic() - self.last_hb > HEARTBEAT_TIMEOUT:
            self.ctl.stop.set()
        n = len(self.cells)
        p, left = self.plan or {}, n - len(self.done)
        s = {"state": self.state, "stage": self.stage, "stage_st": self.stage_st,
             "action": ("" if self.real else "[모의] ") + self.action,
             "calib": {"floor_z": 24.0, "block_t": SQ.THICK}, "plan": self.plan, "plan_result": self.plan_result,
             "stock": {"rows": 2, "cols": 2, "heights": self.heights, "counts": self.counts, "current": -1,
                       "need": left if self.plan else 0, "measured": [h is not None for h in self.heights],
                       "failed": self.failed, "measuring": self.stage == 0, "max_stack": 6, "next": None},
             "flat": {"pass_done": 0, "passes": p.get("passes", 0), "progress": 0.0, "tool": "보관", "mode": p.get("flat_mode", "fast")},
             "place": {"cells": self.cells, "current": self.order[self.cur] if self.plan and self.cur >= 0 else -1,
                       "phase": self.phase_txt},
             "inspect": {"dz": [None] * n, "judge": [0] * n, "current": -1},
             "force": round(self.bot.force, 1), "force_limit": 12.0, "force_warn": 8.4, "height": 0.0,
             "alarm": self.alarm, "ok": len(self.done), "fail": 0, "skip": 0,
             "robot_state": {"RUNNING": "MOVING", "ESTOP": "EMERGENCY_STOP"}.get(self.state, "MOVING" if self.manual else "STANDBY"),
             "speed_pct": self.speed_pct, "gripper_closed": False, "manual": self.manual,
             "resume": {"stage": 2, "cell": min(set(range(n)) - self.done) + 1}
             if self.state == "STOPPED" and 0 < len(self.done) < n else None,
             "config_error": None}
        self.pub.publish(String(data=json.dumps(s, ensure_ascii=False)))


def main():
    rclpy.init()
    node = PavingTask()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.ctl.stop.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
