"""시험용 로봇, 그리퍼, 카메라, 자갈. 자갈은 로봇이 실제로 지나간 길로만 변한다. 실제 로봇과 겹치지 않는 이름을 쓴다."""
import os
import threading
import time

import numpy as np
from dsr_msgs2 import srv
from geometry_msgs.msg import TransformStamped
from onrobot_rg_msgs.srv import SetCommand
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64MultiArray, Header
from tf2_ros import StaticTransformBroadcaster

from paving_flatten import sand_sim as sim
from paving_flatten.evaluate import WALLS
from paving_flatten.height_map import posx_to_matrix, transform
from paving_flatten.site import Area

AREA = Area(304.79, 80.21, (509.6, -116.1), 1.1)                       # 2026-12-23 20:47 에 잰 아래쪽 인도
BED = {"x0": 357.205, "x1": 661.995, "y0": -156.205, "y1": -75.995, "yaw": 1.1}
VIEW = [539.2, -206.2, 274.7, 148.2, 179.94, 148.7]                    # 그때 찍은 자세
HANDEYE = np.array([[-1, 0, 0, 31.2], [0, -1, 0, 78.5], [0, 0, 1, -206.8], [0, 0, 0, 1.0]])
P = f"/f5_{os.getpid()}"                                               # 시험을 여러 개 동시에 돌려도 섞이지 않게 한다
TIP, HIGH = 275.3, 9.7                                                 # 플랜지에서 날끝까지, 카메라 높이 - 로봇 높이
STRETCH = 770.5                                                        # 팔이 이만큼 펴지면 (어깨에서 손목까지 mm) 더 가지 못하고 멈춰 선다 (2026-12-24 20:07 실제 로봇)
reach = lambda pose: float(np.linalg.norm([pose[0], pose[1], pose[2] + 214]))


class World(Node):
    name, robot, hand, points = "f5_world", P + "/robot", P + "/hand", P + "/points"

    def __init__(self, z, real=sim.Params(), length=228.0, tcp="GripperDA_v1", mode=1, width=80.0, held=19.6, hit=0.0, frozen=False, start=VIEW):
        super().__init__(self.name, use_global_arguments=False)
        self.bed, self.length, self.tcp, self.mode, self.width, self.held, self.hit, self.frozen = sim.Bed(z, WALLS, real), length, tcp, mode, width, held, hit, frozen
        self.pose, self.path, self.dip, self.calls, self.goal = list(start), [list(start)], [], [], None
        self.rng, self.lock, self.first = np.random.default_rng(1), threading.RLock(), None
        self.serve()
        self.create_service(SetCommand, self.hand + "/sendCommand", self.on_grip)
        self.joint, self.cloud = self.create_publisher(JointState, self.hand + "_joint_states", 5), self.create_publisher(PointCloud2, self.points, 5)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.transform.rotation.w = "f5_color", "f5_depth", 1.0
        self.caster = StaticTransformBroadcaster(self)
        self.caster.sendTransform(t)
        self.create_timer(0.05, self.on_joint)
        self.create_timer(0.1, self.on_cloud)

    # ---- 로봇: 명령을 받으면 묻는 동안 조금씩 나아간다
    def serve(self):
        for kind, path, answer in ((srv.GetCurrentTcp, "tcp/get_current_tcp", lambda q, r: setattr(r, "info", self.tcp)),
                                   (srv.GetRobotMode, "system/get_robot_mode", lambda q, r: setattr(r, "robot_mode", self.mode)),
                                   (srv.GetRobotState, "system/get_robot_state", lambda q, r: setattr(r, "robot_state", 1)),
                                   (srv.GetCurrentPosx, "aux_control/get_current_posx", lambda q, r: setattr(r, "task_pos_info", [Float64MultiArray(data=[*self.pose, 2.0])])),
                                   (srv.GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx", lambda q, r: setattr(r, "pos", self.flange())),
                                   (srv.GetToolForce, "aux_control/get_tool_force", lambda q, r: setattr(r, "tool_force", [self.force(), 0.0, 5.0, 0.0, 0.0, 0.0])),
                                   (srv.GetCurrentPosj, "aux_control/get_current_posj", lambda q, r: setattr(r, "pos", self.pose)),        # 이 로봇의 관절 각도는 자세와 같은 수다
                                   (srv.Fkin, "motion/fkin", lambda q, r: setattr(r, "conv_posx", q.pos)), (srv.MoveJoint, "motion/move_joint", self.on_turn),
                                   (srv.GetJointTorque, "aux_control/get_joint_torque", None),
                                   (srv.GetExternalTorque, "aux_control/get_external_torque", None), (srv.CheckMotion, "motion/check_motion", self.on_check),
                                   (srv.MoveLine, "motion/move_line", self.on_line), (srv.MoveStop, "motion/move_stop", self.on_stop)):
            def reply(q, r, answer=answer):
                r.success = True
                if answer:
                    answer(q, r)
                return r
            self.create_service(kind, f"{self.robot}/{path}", reply)

    def force(self):
        return self.hit * bool(self.dip and len(self.dip) > 40)

    def flange(self):
        T = posx_to_matrix(self.pose)
        return [*(T[:3, 3] - self.length * T[:3, 2]).tolist(), *self.pose[3:]]

    def on_line(self, q, r):
        self.calls.append(("line", list(q.pos), q.vel[0]))
        n = max(2, int(np.linalg.norm(np.subtract(q.pos[:3], self.pose[:3])) / 2))
        self.goal = [[*(np.array(self.pose[:3]) + k / n * np.subtract(q.pos[:3], self.pose[:3])).tolist(), *q.pos[3:]] for k in range(1, n + 1)]
        self.goal = [g for g in self.goal if reach(g) < STRETCH] or [list(self.pose)]

    def on_turn(self, q, r):
        self.calls.append(("joint", list(q.pos), q.vel))
        self.goal = [(np.array(self.pose) + k / 50 * np.subtract(q.pos, self.pose)).tolist() for k in range(1, 51)]

    def on_check(self, q, r):
        if self.goal:
            self.see(self.goal.pop(0))
        r.status = 2 if self.goal else 0

    def on_stop(self, q, r):
        self.calls.append(("stop", q.stop_mode))
        self.goal = None

    # ---- 자갈: 날이 내려와 있는 동안 지나간 길을 모아, 올라가면 그 길로 쓴다
    def see(self, pose):
        with self.lock:
            self.pose = list(pose)
            self.path.append(self.pose)
            T = posx_to_matrix(self.pose)
            tip = T[:3, 3] + (TIP - 228.0) * T[:3, 2] + [0, 0, HIGH]
            if self.width < 25 and tip[2] < 44 and self.inside(tip):                 # 간격을 재는 높이(45)에서 옆으로 옮기는 것은 쓸기가 아니다
                self.dip.append((*AREA.to_local(tip[None])[0], *T[:3, 0]))
            elif self.dip:
                d, self.dip = np.array(self.dip), []
                move = np.flatnonzero((np.linalg.norm(d[:, :2] - d[0, :2], axis=1) > 0.05) & (np.linalg.norm(d[:, :2] - d[-1, :2], axis=1) > 0.05))
                if len(move):
                    a, b = d[move[0] - 1], d[move[-1] + 1]
                    x = Rotation.from_euler("z", -AREA.yaw, degrees=True).apply(a[3:])      # 날 방향 (u, v, 위)
                    x = x if x[1] > 0 else -x
                    self.act = np.array([*a[:2], *b[:2], np.degrees(np.arctan2(x[0], x[1])), a[2], b[2], np.degrees(np.arcsin(x[2]))])
                    self.bed = self.bed.push(self.act)

    @staticmethod
    def inside(tip):
        u, v, _ = AREA.to_local(tip[None])[0]
        return 0 < u < AREA.length and 0 < v < AREA.width

    # ---- 그리퍼
    def on_grip(self, q, r):
        self.calls.append(("grip", q.command))
        self.width = (self.held if self.pose[1] < -215 else 0.0) if q.command == "c" else int(q.command) / 10 - 7.3
        r.success = True
        return r

    def on_joint(self):
        c = ((self.width + 7.3) / 2 + 14.4 - 108.505 * np.cos(1.41371)) / 55
        self.joint.publish(JointState(name=["finger_joint"], position=[float(np.arccos(c) - 0.76794)]))

    # ---- 카메라: 지금 자세에서 보이는 자갈과 벽
    def on_cloud(self):
        u, v = (a.ravel() for a in np.meshgrid(np.arange(-25, 330, 0.8), np.arange(-25, 105, 0.8), indexing="ij"))
        i, j = (u / sim.CELL).astype(int), (v / sim.CELL).astype(int)
        ok = (u >= 0) & (v >= 0) & (i < sim.SHAPE[0]) & (j < sim.SHAPE[1])
        with self.lock:
            h, pose = np.full(u.shape, 30.0), self.pose
            h[ok] = self.bed.z[i[ok], j[ok]]
        h += self.rng.normal(0, 0.3, h.shape)
        p = transform(np.column_stack([AREA.to_base(np.column_stack([u, v])), h]), np.linalg.inv(posx_to_matrix(pose) @ HANDEYE))
        now = time.time() if not (self.frozen and self.first) else self.first
        self.first = self.first or now
        head = Header(frame_id="f5_depth")
        head.stamp.sec, head.stamp.nanosec = int(now), int(now % 1 * 1e9)
        self.cloud.publish(point_cloud2.create_cloud_xyz32(head, (p / 1000).astype(np.float32)))
