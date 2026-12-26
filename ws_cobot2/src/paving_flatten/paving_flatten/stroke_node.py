"""스크래퍼로 한 번만 쓸고, 전후 높이 지도를 시뮬레이션 예상과 비교한다 (팀 노션 03, 4단계).

act 를 주지 않으면 로봇을 움직이지 않는다. 지금 자세에서 지도를 찍고 쓸기 하나를 골라 예상 지도와 함께 저장한다.
사람이 확인한 뒤 그 act 를 넣고 실행하면 움직인다: 찍기, 스크래퍼 집기, 쓸기, 반납, 처음 자세에서 다시 찍기, 비교.
ros2 run paving_flatten one_stroke --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy [-p way:=diagonal] [-p act:="[...]"]

로봇과 카메라가 연결된 PC 에서 실행한다. 무선으로 연결된 PC 에서는 힘을 늦게 보게 된다.
"""
import csv
import json
import os
import signal
import time
from dataclasses import replace
from datetime import datetime

import numpy as np
import rclpy
from dsr_msgs2 import srv
from onrobot_rg_msgs.srv import SetCommand
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from . import gripper, planner, sand_sim as sim
from .evaluate import WALLS
from .height_map import posx_to_matrix
from .height_map_node import HeightMapNode

PICK = [573.87, -222.85, 55.92, 171.80, 179.02, 82.32]     # 1차 스크래퍼 받침. 높이만 TCP 길이 차이(280 -> 228)만큼 +52
HELD = 19.6                      # 스크래퍼 손잡이의 홈 사이 폭
TRAVEL = 182.0                   # 이보다 낮은 곳에서는 옆으로 움직이지 않는다. 1차 130 + 52. 팔이 닿지 않는 먼 쪽은 top 이 낮춘다
REACH = 757.0                    # 어깨에서 손목까지 이보다 멀리 펴지 않는다 (mm). 찍는 자리가 756. 다 펴면 779 이고, 2026-12-24 실제로 772 인 자리에 1.3 mm 를 남기고 가지 못했다
AIR = 5.0                        # 공중에서 지나가기만 하는 자리는 이만큼 못 미쳐도 도착으로 본다 (mm)
FORCE = 30.0                     # 힘이 이만큼 넘게 변하면 멈춘다 (N). 1차 한계와 같음. 1차 쓸기 74번의 최대는 18.6
CLEAR = 5.0                      # 날과 벽 사이. 카메라와 로봇의 옆 방향 차이가 2~3 mm
LOWEST = 17.0                    # 날끝의 가장 낮은 높이 (카메라 높이). 바닥 돌기 윗면 16 + 1
PUSH = 15.0                      # 한 번에 미는 양의 상한 (mL)
UP = 45.0                        # 날을 내리기 전에 멈추는 날끝 높이 (카메라 높이). 벽 돌기보다 약 10 mm 위
NEAR = 3.0                       # 날 아래에서 가장 높은 것 위로 이만큼 남을 때까지 빠르게 내린다. 카메라 높이 보정의 흔들림 약 1 mm와 지도 오차 약 1 mm에 여유
FAST, SLOW = 20.0, 2.0           # 빠르게, 천천히 내리는 속도 (mm/s)
MOVED = 1.5                      # 찍은 벽이 bed 파일의 자리와 이보다 많이 다르면 움직이지 않는다 (mm)
WAYS = {"": None, "length": (0, 20), "diagonal": (20, 70), "width": (70, 90)}      # 고를 이동 방향. 길이 방향 0도, 폭 방향 90도


class Touch(RuntimeError):
    """힘이 한도보다 많이 변함."""


def above(z, act, room=5.0):
    """쓸기 시작점에서 날끝 가운데를 빠르게 내려도 되는 높이 (카메라 높이). 날 둘레 room mm 안에서 가장 높은 자갈보다 NEAR 위다."""
    u, v = (np.indices(z.shape) + 0.5) * sim.CELL - np.reshape(act[:2], (2, 1, 1))
    s, c, half = np.sin(np.radians(act[4])), np.cos(np.radians(act[4])), sim.Params().blade / 2
    top = z[(np.abs(u * s + v * c) < half + room) & (np.abs(u * c - v * s) < room)].max()
    return float(np.clip(top + NEAR + half * np.tan(np.radians(abs(act[7]))), act[5], UP))      # 기운 날은 한쪽 끝이 더 낮다


def gap(a, b):
    """두 자세의 거리(mm)와 각도 차이(도)."""
    A, B = posx_to_matrix(a), posx_to_matrix(b)
    return np.linalg.norm(A[:3, 3] - B[:3, 3]), np.degrees(Rotation.from_matrix(A[:3, :3].T @ B[:3, :3]).magnitude())


def top(pose):
    """그 자리에서 옆으로 움직이는 높이. TRAVEL 이고, 팔이 REACH 넘게 펴지는 먼 쪽에서는 그만큼 낮다 (인도의 먼 모서리에서 118. 그쪽에는 벽보다 높은 것이 없다)."""
    return min(TRAVEL, float(np.sqrt(max(REACH ** 2 - pose[0] ** 2 - pose[1] ** 2, 0.0))) - 214.0)       # 214: 손목이 손끝보다 228 + 121 높고 어깨 높이가 135


class Late(RuntimeError):
    """힘은 그대로인데 제때 도착하지 못했다."""


class OneStroke(Node):
    force = FORCE

    def __init__(self, name="one_stroke"):
        super().__init__(name)
        self.act = list(self.declare_parameter("act", [0.0] * 8).value)
        self.way = WAYS[self.declare_parameter("way", "").value]
        self.robot = self.declare_parameter("robot", "/dsr01/dsr_controller2").value
        hand = self.declare_parameter("gripper", "/onrobot").value
        self.pick_pose = [float(v) for v in self.declare_parameter("pick", PICK).value]      # 받침이 1차 자리에서 옮겨졌을 때만 준다
        self.side = [float(v) for v in self.declare_parameter("blade_side", [0.0, 0.0]).value]    # 쥔 날끝이 기준점에서 벗어난 양 (공구 x, y mm)
        self.out = os.path.join(os.path.expanduser(self.declare_parameter("out", f"~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/{name}").value),
                                datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        os.makedirs(self.out)
        self.log_file = open(os.path.join(self.out, "run.log"), "a", buffering=1)
        self.csv_file = open(os.path.join(self.out, "robot.csv"), "w", buffering=1)
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["time", "stage", *(f"{k}{i}" for k in ("pose", "force", "joint", "joint_torque", "external_torque") for i in range(1, 7))])
        self.stage, self.asked, self.width, self.moved = "시작", {}, None, False
        self.hand = self.create_client(SetCommand, hand + "/sendCommand")
        self.create_subscription(JointState, hand + "_joint_states", self.on_hand, 5)

    def log(self, text):
        self.log_file.write(f"{datetime.now().astimezone().isoformat(timespec='milliseconds')} {text}\n")
        self.get_logger().info(text)

    # ---- 로봇
    def ask(self, kind, path, /, **kw):
        c = self.asked.get(path) or self.asked.setdefault(path, self.create_client(kind, f"{self.robot}/{path}"))
        return self.call(c, kind.Request(**kw))

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"서비스 없음: {client.srv_name}")
        f = client.call_async(request)
        rclpy.spin_until_future_complete(self, f, timeout_sec=2.0)
        if not f.done() or not f.result().success:
            raise RuntimeError(f"서비스 응답 없음 또는 실패: {client.srv_name}")
        return f.result()

    def state(self):
        """지금 자세와 힘. 축 각도와 토크까지 robot.csv 에 남긴다."""
        x = self.ask(srv.GetCurrentPosx, "aux_control/get_current_posx").task_pos_info[0].data[:6]
        f = self.ask(srv.GetToolForce, "aux_control/get_tool_force").tool_force
        self.csv.writerow([f"{time.time():.3f}", self.stage, *(round(float(v), 4) for v in (
            *x, *f, *self.ask(srv.GetCurrentPosj, "aux_control/get_current_posj").pos,
            *self.ask(srv.GetJointTorque, "aux_control/get_joint_torque").jts,
            *self.ask(srv.GetExternalTorque, "aux_control/get_external_torque").ext_torque))])
        return list(x), np.array(f[:3])

    def move(self, pose, speed, rest=None, *, near=1.0, stop=None, accel=None, vertical_from=None, return_from=None):
        """직선 이동. 힘이 rest(없으면 출발할 때)보다 stop N(없으면 self.force) 넘게 변하거나 near mm 안에 도착하지 못하면 중단한다. 반환: 가장 많이 변한 힘 (N)."""
        (now, force), pose = self.state(), [float(v) for v in pose]
        if vertical_from is not None or return_from is not None:
            start = vertical_from if vertical_from is not None else return_from
            if max(gap(now, start)) > 1.0:
                raise RuntimeError("이동 직전에 출발 자세가 달라짐")
            if not np.isfinite(rest).all() or np.linalg.norm(force - rest) > stop:
                raise Touch("이동 직전에 기준 힘 오류 또는 힘 변화 한도 초과")
        if vertical_from is not None:
            if pose[2] >= now[2]:
                raise RuntimeError("수직 하강 방향 오류")
            pose = [*now[:2], pose[2], *now[3:]]
        elif return_from is not None:
            if now[2] < TRAVEL or return_from[2] < TRAVEL:
                if pose[2] <= now[2] or pose[:2] + pose[3:] != return_from[:2] + return_from[3:]:
                    raise RuntimeError("낮은 위치의 복귀는 수직 상승만 가능")
                pose = [*now[:2], pose[2], *now[3:]]
            elif pose[2] < TRAVEL:
                raise RuntimeError("복귀 중 수평 이동 높이 미달")
        far, turn = gap(now, pose)
        if far < 0.05 and turn < 0.05:
            return 0.0
        self.moved = True
        self.ask(srv.MoveLine, "motion/move_line", pos=pose, vel=[float(speed), 30.0],
                 acc=[2.0 * speed if accel is None else float(accel), 60.0], sync_type=1)
        return self.arrive(pose, force if rest is None else rest, 5 + 2 * max(far / speed, turn / 30), near=near, stop=stop)

    def arrive(self, pose, rest, limit, *, near=1.0, stop=None):
        """pose 에 near mm 안으로 도착할 때까지 힘을 본다. 힘이 rest 보다 stop N(없으면 self.force) 넘게 변하면 Touch, limit 초 안에 도착하지 못하면 Late. 반환: 가장 많이 변한 힘 (N)."""
        end, felt, stop = time.monotonic() + limit, 0.0, self.force if stop is None else stop
        while True:
            busy = self.ask(srv.CheckMotion, "motion/check_motion").status
            now, force = self.state()
            felt = max(felt, np.linalg.norm(force - rest))
            if felt > stop:
                raise Touch(f"{self.stage}: 힘이 {felt:.1f} N 변함, 자세 {np.round(now, 1).tolist()}")
            far, turn = gap(now, pose)
            if not busy and far < near and turn < 1:
                return felt
            if time.monotonic() > end:
                raise Late(f"{self.stage}: 목표까지 {far:.1f} mm, {turn:.1f}도 남기고 도착하지 못함 {np.round(pose, 1).tolist()}")

    def go(self, pose, speed=100.0):
        """위로, 옆으로, 아래로. 옆으로는 top 이상에서만 움직인다."""
        now = self.state()[0]
        self.move([*now[:2], max(now[2], top(now)), *now[3:]], speed, near=AIR)
        self.move([*pose[:2], max(pose[2], top(pose)), *pose[3:]], speed, near=AIR)
        self.move(pose, speed)

    # ---- 그리퍼
    def on_hand(self, msg):                                  # 드라이버의 관절 각도를 손가락 사이 폭으로 바꾼다 (jhk paving_task 와 같은 식)
        self.width = float(2 * (np.cos(msg.position[0] + 0.76794) * 55 - 14.4 + 108.505 * np.cos(1.41371)) - 7.3)

    def grip(self, command):
        """그리퍼를 움직이고 멈출 때까지 기다린다. 반환 폭."""
        self.call(self.hand, SetCommand.Request(command=command))
        seen, end = [], time.monotonic() + 6
        while time.monotonic() < end and not (len(seen) > 15 and np.ptp(seen[-5:]) < 0.3):
            t = time.monotonic() + 0.1
            while time.monotonic() < t:
                rclpy.spin_once(self, timeout_sec=0.02)
            seen.append(self.width)
        self.log(f"그리퍼 {command} 폭 {self.width:.1f}")
        return self.width

    def pick(self):
        self.stage = "집기"
        self.grip("450")
        self.go(self.dock(70))
        self.move(self.dock(30), 50)
        self.move(self.dock(0), 10)
        width = self.grip("c")
        if abs(width - HELD) > 2:
            raise RuntimeError(f"스크래퍼를 제대로 잡지 못함: 폭 {width:.1f} mm (정상 {HELD})")
        self.move(self.dock(30), 10)
        self.move(self.dock(70), 50)

    def put(self):
        self.stage = "반납"
        self.go(self.dock(70))
        self.move(self.dock(30), 50)
        self.move(self.dock(5), 10)                          # 집은 높이까지 내리면 받침에 먼저 닿는다 (1차 실기)
        self.grip("450")
        self.move(self.dock(30), 10)
        self.move(self.dock(70), 50)

    def dock(self, up):
        return [*self.pick_pose[:2], self.pick_pose[2] + up, *self.pick_pose[3:]]

    def still(self):
        """멈춘 자리에서 잰 힘. 내리는 동안의 변화는 이 값과 비교한다."""
        time.sleep(0.3)
        rest, end = [], time.monotonic() + 0.5               # 로봇의 힘 값은 0.1 초마다 바뀐다 (jhk 실측)
        while time.monotonic() < end:
            rest.append(self.state()[1])
        return np.mean(rest, 0)

    def sweep(self, act, area, z=None):
        """z: 쓸기 전의 높이 지도. 주면 자갈이 있는 높이를 알고 있으므로 그 위까지는 빠르게 내린다."""
        self.stage = "쓸기"
        a, b = gripper.from_stroke(act, area, side=self.side)
        self.go([*a[:2], a[2] + UP - act[5], *a[3:]])
        rest = self.still()
        if z is not None:
            self.move([*a[:2], a[2] + above(z, act) - act[5], *a[3:]], FAST, rest)
        self.move(a, SLOW, rest)
        self.move(b, 10, rest)
        self.move([*b[:2], top(b), *b[3:]], 50, rest)

    # ---- 순서
    def check(self, holding=False, high=True):
        """움직여도 되는 상태인지. 아니면 RuntimeError. holding: 스크래퍼를 쥐고 있어야 하는 때. high: 이미 찍는 자리의 높이여야 하는 때."""
        name = self.ask(srv.GetCurrentTcp, "tcp/get_current_tcp").info
        tcp, flange = self.state()[0], list(self.ask(srv.GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx").pos)
        far = gap(gripper.from_flange(flange), tcp)[0]
        mode, state = self.ask(srv.GetRobotMode, "system/get_robot_mode").robot_mode, self.ask(srv.GetRobotState, "system/get_robot_state").robot_state
        end = time.monotonic() + 3
        while self.width is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.log(f"TCP {name!r} 기준 228 mm 와 차이 {far:.2f} mm, 모드 {mode}, 상태 {state}, 그리퍼 폭 {self.width}, 자세 {np.round(tcp, 1).tolist()}")
        for bad, why in ((name != "GripperDA_v1" or far > 0.5, "TCP 가 GripperDA_v1, 228 mm 가 아님"), (mode != 1 or state != 1, "로봇이 자동 모드의 대기 상태가 아님"),
                         (self.width is None, "그리퍼 신호 없음"), (self.width and not holding and (15 < self.width < 30 or 70 < self.width < 79), "그리퍼가 무엇을 쥐고 있는 폭. 블록이면 빼고 다시 실행할 것"),
                         (holding and abs(self.width - HELD) > 2, "스크래퍼를 쥐고 있는 폭이 아님"),
                         (high and tcp[2] < TRAVEL, f"높이 {TRAVEL:.0f} mm 이상인 찍는 자리에서 시작해야 함")):
            if bad:
                raise RuntimeError(why)
        return tcp

    def see(self, name):
        """지금 자세에서 높이 지도를 새로 찍는다."""
        node = HeightMapNode(os.path.join(self.out, name))
        try:
            area, z, info = node.run()
        finally:
            node.destroy_node()
        if z is None:
            raise RuntimeError(f"{name} 지도를 쓸 수 없음: {info['reason']}")
        return area, z, info, node.got

    def place(self, name, area, info):
        """찍은 벽이 bed 파일의 자리에 있는지. 아니면 RuntimeError."""
        shift = np.array(info["bed_shift"])
        if np.isnan(shift).any():
            raise RuntimeError("벽 옆 자갈이 높아 인도 위치를 확인하지 못함. 벽보다 5 mm 넘게 낮추고 다시 할 것")
        if np.abs(shift).max() > MOVED:
            (x, y), a, b = area.to_base([[area.length / 2 + shift[0], area.width / 2 + shift[1:].mean()]])[0], area.length / 2, area.width / 2
            found = {"x0": x - a, "x1": x + a, "y0": y - b, "y1": y + b, "yaw": area.yaw + np.degrees((shift[2] - shift[1]) / (a - 10))}
            with open(os.path.join(self.out, "bed_found.json"), "w") as f:
                json.dump(found, f, indent=1)
            raise RuntimeError(f"벽이 bed 파일의 자리와 {np.round(shift, 1).tolist()} mm 다름 (u, 로봇 쪽 v, 먼 쪽 v. {MOVED} mm 까지). "
                               f"{name}/map.png 에서 벽을 확인하고 bed 를 {self.out}/bed_found.json 으로 바꿔 다시 실행할 것")

    def allow(self, before, act, p):
        """한도 안의 쓸기인지. 아니면 RuntimeError. 반환 (날끝의 가장 낮은 높이, 미는 양)."""
        low = act[5:7].min() - p.blade / 2 * np.tan(np.radians(abs(act[7])))
        push = sim.sweep(before, act, p)[1][0]
        for bad, why in ((not sim.fits(act[None], p=p)[0] or np.abs(sim.limit(act, p=p)[0] - act).max() > 0.01, f"날과 벽 사이가 {p.clear} mm 보다 좁음"),
                         (low < LOWEST, f"날끝 {low:.1f} mm 가 {LOWEST} mm 보다 낮음"), (push > PUSH, f"미는 양 {push:.1f} mL 가 {PUSH} mL 보다 많음"),
                         (np.abs(self.side).max() > 10, f"날끝이 {self.side} mm 벗어남. 10 mm 를 넘으면 다시 쥘 것")):
            if bad:
                raise RuntimeError(why)
        return low, push

    def stroke(self, act, area, view, info, got, name, z=None):
        """집기, 쓸기, 반납, 처음 자세에서 다시 찍기. 반환은 see 와 같다. z 는 sweep 과 같다."""
        self.pick()
        self.sweep(act, area, z)
        self.put()
        self.stage = "복귀"
        self.go(view)
        stopped = time.monotonic()
        time.sleep(0.5)
        new = self.see(name)
        if new[2]["stamp"][0] - info["stamp"][1] < stopped - got:             # 카메라 시계끼리, 이 PC 시계끼리 비교한다
            raise RuntimeError("로봇이 멈추기 전에 찍힌 영상이라 비교하지 않음")
        return new

    def run(self):
        view = self.check()
        area, before, info, got = self.see("before")
        self.place("before", area, info)
        p = sim.Params(clear=CLEAR)
        bed = sim.Bed(before, WALLS, p)
        go = any(self.act)
        if not go:
            acts, _ = planner.plan(bed, np.random.default_rng(0), max_strokes=1, way=self.way)
            if not acts:
                return self.log("쓸 필요가 없거나 고를 쓸기가 없음")
            self.act = acts[0].tolist()
        act = np.array(self.act)
        low, push = self.allow(before, act, p)
        expect = bed.push(act).z
        poses = gripper.from_stroke(act, area, side=self.side)
        self.save("plan", {"act": act.tolist(), "gripper_poses": poses, "blade_side": self.side, "push_mL": push, "lowest_blade": low}, area, act, before=before, expect=expect)
        self.log(f"쓸기 {np.round(act, 1).tolist()} 미는 양 {push:.1f} mL, 그리퍼 {np.round(poses, 1).tolist()}")
        if not go:
            return self.log(f"로봇은 움직이지 않음. {self.out}/plan.png 를 확인한 뒤 움직이려면: -p act:=\"{[round(float(v), 4) for v in act]}\"")

        _, after, *_ = self.stroke(act, area, view, info, got, "after", before)
        self.compare("result", before, after, expect, act, area, p)

    def compare(self, name, before, after, expect, act, area, p):
        """쓸고 난 지도를 예상과 비교해 저장한다."""
        dig = planner.fit_dig(before, after, act, WALLS, p)
        fitted = sim.Bed(before, WALLS, replace(p, dig=dig)).push(act).z
        cells = np.abs(expect - before) > 0.5                # 바뀔 것으로 예상한 칸
        rms = lambda e: float(np.sqrt((e[cells] ** 2).mean()))
        result = {"act": act.tolist(), "dig": dig, "error_fitted": rms(after - fitted), "error_expected": rms(after - expect), "error_unchanged": rms(after - before),
                  "volume_change_mL": float((after - before).sum() * sim.CELL ** 2 / 1000),
                  "flat_before": [float(x) for x in planner.score(before)[:2]], "flat_after": [float(x) for x in planner.score(after)[:2]]}
        self.save(name, result, area, act, before=before, after=after, expect=expect, fitted=fitted)
        self.log(f"파고든 깊이 {dig:.1f} mm (예상 {p.dig}), 바뀐 칸의 오차 {result['error_expected']:.2f} mm, 깊이를 맞추면 {result['error_fitted']:.2f} mm (그대로라고 보면 {result['error_unchanged']:.2f}), "
                 f"블록 폭으로 평균 낸 높이의 (평균, 최대) 차이 {np.round(result['flat_before'], 2).tolist()} -> {np.round(result['flat_after'], 2).tolist()} mm")

    def save(self, name, info, area, act, **maps):
        with open(os.path.join(self.out, name + ".json"), "w") as f:
            json.dump(info, f, ensure_ascii=False, indent=1)
        np.savez_compressed(os.path.join(self.out, name + ".npz"), **maps)

        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        shown = {"쓸기 전": maps["before"], "예상": maps["expect"]}
        if "after" in maps:
            shown |= {"쓸기 후 (실제)": maps["after"], "실제 - 예상": maps["after"] - maps["expect"], "실제 - 깊이를 맞춘 계산": maps["after"] - maps["fitted"]}
        fig, axes = plt.subplots(len(shown), 1, figsize=(10, 2.7 * len(shown)), layout="constrained", sharex=True)
        lo, hi = np.percentile(maps["before"], [1, 99])
        for ax, (title, z) in zip(axes, shown.items()):
            kw = dict(cmap="RdBu_r", vmin=-5, vmax=5) if "-" in title else dict(cmap="viridis", vmin=lo, vmax=hi)
            im = ax.imshow(z.T, origin="lower", extent=(0, sim.SHAPE[0] * sim.CELL, 0, sim.SHAPE[1] * sim.CELL), **kw)
            fig.colorbar(im, ax=ax, label="차이 (mm)" if "-" in title else "카메라 높이 (mm)")
            for (u, v), line in ((act[:2], "--"), (act[2:4], "-")):              # 날의 시작(점선)과 끝(실선)
                d = sim.Params().blade / 2 * np.array([np.sin(np.radians(act[4])), np.cos(np.radians(act[4]))])
                ax.plot([u - d[0], u + d[0]], [v - d[1], v + d[1]], line, color="red", lw=2)
            ax.annotate("", act[2:4], act[:2], arrowprops=dict(arrowstyle="->", color="red", lw=1.5))
            ax.set(title=title, ylabel="폭 방향 v (mm)")
        axes[-1].set_xlabel("인도 길이 방향 u (mm) · 빨강: 날의 시작(점선)에서 끝(실선)")
        fig.savefig(os.path.join(self.out, name + ".png"), dpi=130)
        plt.close(fig)


def main(kind=OneStroke):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)          # 끄는 도중에도 정지 명령을 보낼 수 있게 직접 처리한다
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, signal.default_int_handler)
    node = kind()
    code = 0
    try:
        node.run()
    except (Exception, KeyboardInterrupt) as e:
        code = 1
        stopped = None
        if node.moved:
            try:
                node.ask(srv.MoveStop, "motion/move_stop", stop_mode=1)
                stopped = "정지 명령을 보냄. 정지 명령 응답 성공"
            except Exception as again:
                stopped = f"정지 명령 실패: {again}. 비상정지를 누를 것"
            else:
                if isinstance(e, Touch) and hasattr(node, "record_stop"):
                    try:
                        node.record_stop()
                    except Exception as problem:
                        stopped += f" / 복귀 기록 불가: {problem}"
        node.log(f"중단 {type(e).__name__}: {e}")
        if stopped:
            node.log(stopped)
    finally:
        node.log(f"종료 code={code} 저장={node.out}")
        node.destroy_node()
        rclpy.try_shutdown()
    return code
