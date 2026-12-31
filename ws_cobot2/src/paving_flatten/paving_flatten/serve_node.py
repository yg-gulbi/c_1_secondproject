"""HMI 의 영역 평탄화 요청을 기다렸다가 하나씩 실행하고 상태와 결과를 알린다. docs/parts/flatten/design-v2.md 의 인터페이스

ros2 run paving_flatten flatten_serve --ros-args -p go:=true -p find:=true -p handeye:=T_gripper2camera.npy [-p pick:=...] [-p blade_side:=...]
인도 전체 요청(area 만)은 PPO 전체 쓸기(ppo_node)로, 영역 요청과 판정은 v2(region_node)로 한다. -p method:=v2 를 주면 모두 v2 로 한다.
flatten_region 과 같은 값을 받는다. go 를 주지 않으면 요청을 받아도 계획만 하고 로봇을 움직이지 않는다. 터미널에서 묻지 않는다 (each 는 쓰지 않음).

요청 request_topic (기본 /paving/flat_request, std_msgs/String 의 JSON. 이름은 팀과 정하기 전의 임시값)
  {"req_id": "20261226-0001", "kind": "fix" | "check", "region": {...}, "exclude": [...], "d": null}
  {"req_id": "...", "kind": "fix", "area": "lower" | "upper" | "both"}      인도 전체. both 는 아래쪽, 위쪽 순서로 하고 답의 areas 에 인도마다의 결과를 넣는다
  선택 "last": 1~50  인도 하나의 쓸기 한도 (12-29 chan, HMI 계획의 횟수). 없으면 repair.LAST(10). PPO 는 이 값을 쓰지 않고 늘 최대 15 (ppo_node.SAME). 합격하면 그 전에 끝남
  선택 "ok": 1~4 mm  받기만 하고 쓰지 않는다. 합격 기준은 늘 repair.PASS (8 mm 네모). "row": region 과 같은 네모. 시작할 때보다 나빠져도
       끝내지 않고 last 번까지 쓴다 (2026-12-31 사용자 결정). 합격은 이 자리만이 아니라 region 전체로 본다 (2026-12-31)
  {"req_id": "...", "kind": "stop"}      지금 하는 일을 그 자리에서 멈춘다. 어느 요청이 실행 중이든 듣는다
답 result_topic (기본 /paving/flat_result, 마지막 값 유지)
  {"req_id", "seq", "state": "accepted" | "running" | "done" | "rejected" | "failed", "reason", "holding": 스크래퍼를 쥐고 있는지, ...}
  done 과 failed 는 스크래퍼를 반납하고 찍는 자리로 돌아온 뒤, 또는 멈춘 뒤에만 보낸다. seq 는 노드를 다시 켜도 늘기만 한다.

같은 req_id 는 한 번만 실행하고, 끝난 요청이 다시 오면 그 답을 다시 보낸다 (노드를 다시 켜면 잊는다). 실행 중에 다른 요청이 오면 거절한다.
멈췄거나 스크래퍼를 쥔 채 끝났으면 사람이 확인하고 노드를 다시 켤 때까지 요청을 거절한다.
  단, 요청에 "again": true 가 있으면 다시 받는다 (12-30 jhk 사용자). 작업 노드가 HMI [재시도]·[시작] 을 받아 스크래퍼를 받침에 돌려놓은 뒤에 붙인다. 로봇 상태와 그리퍼 폭은 시작할 때 check 가 다시 본다.
"""
import json
import queue
import signal
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from . import region, repair, stroke_node
from .ppo_node import FlattenPPO, whole
from .region_node import SAID, FlattenRegion

ENDED = ("done", "rejected", "failed")
BOTH = ("lower", "upper")


class Serve(Node):
    def __init__(self):
        super().__init__("flatten_serve")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.out = self.create_publisher(String, p("result_topic", "/paving/flat_result"), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.lock, self.seq, self.last, self.todo = threading.RLock(), 0, {}, queue.Queue()      # last: req_id 마다 마지막 답
        self.now, self.job, self.halted, self.blocked = None, None, False, None                # 실행 중인 req_id 와 노드, 정지 요청을 받았는지, 더 받지 않는 이유
        self.method = p("method", "ppo")
        if self.method not in ("ppo", "v2"):
            raise ValueError(f"method 는 ppo 나 v2: {self.method!r}")
        self.create_subscription(String, p("request_topic", "/paving/flat_request"), self.on_request, 10)

    def say(self, req_id, keep=True, **more):
        with self.lock:
            self.seq = max(self.seq + 1, int(time.time() * 1000))
            msg = dict(req_id=req_id, seq=self.seq, **more)
            if keep:
                self.last[req_id] = msg
            self.out.publish(String(data=json.dumps(msg, ensure_ascii=False)))
        self.get_logger().info(f"답 {msg['state']} {req_id}: {msg.get('reason', '')}")

    def on_request(self, msg):
        try:
            d = json.loads(msg.data)
            req_id, kind = d["req_id"], d.get("kind", "fix")
            if not isinstance(req_id, str) or not req_id:
                raise ValueError("req_id 는 비어 있지 않은 글자여야 함")
            last = d.get("last")                                       # 12-29 chan: 쓸기 한도 (없으면 repair.LAST)
            if last is not None and (isinstance(last, bool) or not isinstance(last, int) or not 1 <= last <= repair.MAX_LAST):
                raise ValueError(f"last 는 1~{repair.MAX_LAST} 정수여야 함: {last!r}")
            if d.get("ok") is not None and not 1 <= float(d["ok"]) <= 4:
                raise ValueError(f"ok 는 1~4 mm 여야 함: {d['ok']!r}")
            if d.get("row"):
                region.request({"region": d["row"]})
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            return self.say(None, False, state="rejected", reason=f"요청을 읽을 수 없음: {e!r}")
        with self.lock:
            if kind == "stop":
                if self.now is None:
                    return self.say(req_id, False, state="done", reason="실행 중인 요청이 없음")
                self.halted = True
                if self.job:
                    self.job.halt.set()
                return
            if req_id in self.last:                                    # 같은 요청은 다시 실행하지 않는다
                return self.say(req_id, **{k: v for k, v in self.last[req_id].items() if k not in ("req_id", "seq")})
            if self.blocked and self.now is None and d.get("again") is True:
                self.get_logger().info(f"사람이 확인하고 다시 시작함. 잠금을 풂: {self.blocked}")
                self.blocked = None
            if why := self.blocked or (self.now and f"다른 요청 {self.now} 을 실행 중"):
                return self.say(req_id, False, state="rejected", reason=why)
            self.now, self.halted = req_id, False
            self.say(req_id, state="accepted", reason="")
        self.todo.put(d)

    def work(self, d):
        """요청 하나를 끝까지 한다. both 는 한쪽이 불합격이어도 이어서 하고, 실행이 실패하거나 거절되면 거기서 끝낸다."""
        req_id, parts, why, holding = d["req_id"], {}, None, False
        if d.get("area") != "both":
            end, why, holding = self.one(d)
        elif "region" in d:
            end = dict(state="rejected", reason="both 에는 region 을 함께 줄 수 없음")
        else:
            for name in BOTH:
                parts[name], why, holding = self.one(dict(d, area=name), area=name)
                if parts[name]["state"] != "done" and parts[name]["reason"] != SAID["limit"]:
                    break
            bad = [k for k in BOTH if not parts.get(k, {}).get("pass")]
            end = dict(state=parts[name]["state"], reason=f"불합격: {', '.join(bad)}. {parts[name]['reason']}" if bad else "합격", areas=parts, **{"pass": not bad})
        with self.lock:
            self.job = self.now = None
            self.say(req_id, **end, holding=holding, blocked=bool(self.blocked))      # blocked: 움직이다 멈춤. 사람이 보기 전에는 움직이면 안 된다
        if isinstance(why, KeyboardInterrupt):
            raise why

    def one(self, d, **where):
        """인도 하나를 새 실행 폴더에서 끝까지 한다. 반환 (마지막 답, 멈춘 이유, 스크래퍼를 쥐고 있는지)."""
        req_id, end, node, why = d["req_id"], {}, None, None

        def tell(**more):                                              # 마지막 답은 반납까지 끝난 뒤에 보낸다
            end.clear()
            end.update(more)
            if more["state"] not in ENDED:
                self.say(req_id, **more, **where)
        try:
            if self.method == "ppo" and whole(d):
                node = FlattenPPO(d)
            else:
                node = FlattenRegion()
                node.asked = d
            node.each, node.tell = False, tell
            with self.lock:
                self.job = node
                if self.halted:
                    node.halt.set()
            node.log(f"요청 {json.dumps(d, ensure_ascii=False)}")
            stroke_node.execute(node)
            why = node.why
        except Exception as e:                                         # 노드를 만들지 못함 (파라미터 오류 등)
            why = e
        if why is not None:
            end.update(state="failed", reason=str(why) or type(why).__name__)
        elif end.get("state") not in ENDED:                            # 계획만 했다
            end.update(state="done", reason=end.get("reason", ""))
        holding = bool(node and node.holding)
        with self.lock:
            if node and (holding or node.fault or isinstance(why, (stroke_node.Halted, KeyboardInterrupt))):
                self.blocked = f"앞 요청 {req_id} 이 멈춘 채 끝남 ({end['reason']}). 로봇과 스크래퍼를 확인하고 노드를 다시 켤 것"
        if node:
            node.log_file.close()
            node.csv_file.close()
            node.destroy_node()
        return dict(end), why, holding

    def run(self):
        while rclpy.ok():
            try:
                d = self.todo.get(timeout=0.2)
            except queue.Empty:
                continue
            self.work(d)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)          # 끄는 도중에도 정지 명령을 보낼 수 있게 직접 처리한다 (stroke_node 와 같다)
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, signal.default_int_handler)
    node, ex = Serve(), SingleThreadedExecutor()
    ex.add_node(node)
    ear = threading.Thread(target=ex.spin, daemon=True)                 # 실행 중에도 정지 요청을 듣는다
    ear.start()
    node.get_logger().info("평탄화 요청을 기다림")
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        ear.join(2.0)
        node.destroy_node()
        rclpy.try_shutdown()
