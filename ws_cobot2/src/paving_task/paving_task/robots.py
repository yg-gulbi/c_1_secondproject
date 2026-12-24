"""모의 로봇과 실제 로봇. 둘 다 같은 함수를 갖는다: go, lower, grip, width, scan, check_bed, prepare."""
import threading
import time

import numpy as np

from paving_task import plan as PL
from paving_task.sequence import Alarm, THICK, YAW, Z_HIGH, travel_z

PRE = "/dsr01/dsr_controller2/"
GRAVEL = 24.0
VIEW_ORI = [131.15, 179.97, 131.66]


class Stopped(Exception):
    pass


class Control:
    """정지·일시정지 신호. 이동 명령은 모두 gate() 를 지난다."""
    def __init__(self):
        self.stop, self.pause = threading.Event(), threading.Event()

    def gate(self):
        while True:
            if self.stop.is_set():
                raise Stopped
            if not self.pause.is_set():
                return
            time.sleep(0.05)

    def sleep(self, sec):
        t = time.monotonic()
        while time.monotonic() - t < sec:
            self.gate()
            time.sleep(0.02)


class FakeRobot:
    """로봇·카메라 없이 순서만 흉내. 3번 칸은 맨 위가 불량."""
    def __init__(self, ctl, speed=lambda: 1.0, scale=1.0):
        self.ctl, self.speed, self.scale = ctl, speed, scale
        self.counts, self.red = [4, 4, 5, 6], [0.0, 0.0, 0.5, 0.0]
        self.w, self.next_w, self.moves, self.force = 95.0, 0.0, [], 0.0

    def go(self, p, v):
        self.ctl.sleep(0.35 * self.scale / self.speed())
        self.moves.append(p)

    def lower(self, p, limit, v):
        self.go(p, v)
        return False

    def grip_start(self, w):
        pass

    def grip(self, w):
        self.ctl.sleep(0.2 * self.scale)
        self.w = self.next_w if w == "close" else float(w)
        if w != "close":                       # 벌린 폭으로 다음에 잡힐 폭을 흉내
            self.next_w = {95.0: 74.4, 45.0: 23.6}.get(float(w), 1.4)
        elif self.next_w > 5:                  # 잡음 -> 마지막으로 본 칸에서 하나 줄어듦
            self.counts[self.best] -= 1
        return self.w

    def width(self):
        return self.w

    def scan(self):
        self.ctl.sleep(0.5 * self.scale)
        out = []
        for i, n in enumerate(self.counts):
            x, y = ((280, 152), (280, 40), (229, 152), (229, 40))[i]
            out.append({"slot": i + 1, "count": n, "ok": True, "why": "", "defect": self.red[i] >= 0.15,   # 12-23 chan: 모의 불량 칸 (검사 알고리즘 결과 흉내)
                        "top_z": 11.0 + THICK * n,
                        "pick": [x, y, 11.0 + THICK * n, 90.0] if n else None})
        good = [i for i, n in enumerate(self.counts) if n and self.red[i] < 0.15]
        self.best = max(good, key=lambda i: (self.counts[i], -i)) if good else None
        return out

    def start(self, hand_only=False):
        pass

    def height(self):
        return self.moves[-1][2]

    def xy(self):
        return self.moves[-1][:2]

    def check_bed(self, area, blocks, measure):
        self.ctl.sleep(0.3 * self.scale)
        return 0, None

    def check_path(self, blocks):
        pass

    def view(self, area="upper"):
        self.ctl.sleep(0.3 * self.scale)

    def halt(self):
        pass


class RealRobot:
    def __init__(self, node, group, ctl, speed):
        from cv_bridge import CvBridge
        from dsr_msgs2.srv import (CheckMotion, GetCurrentPosj, GetCurrentPosx, GetCurrentTcp, GetCurrentToolFlangePosx,
                                   GetRobotMode, GetRobotState, GetToolForce, Ikin, MoveLine, MoveStop)
        from onrobot_rg_msgs.srv import SetCommand
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from ament_index_python.packages import get_package_share_directory
        from paving_stock import defect
        self.node, self.ctl, self.speed, self.force = node, ctl, speed, 0.0
        self.bridge, self.K, self.j, self.color, self.depths = CvBridge(), None, None, None, None
        self.g2c = np.load(get_package_share_directory("paving_vision") + "/config/T_gripper2camera.npy")
        self.defect = defect.make("auto")
        log = node.get_logger()
        if self.defect.yolo.ready():
            log.info(self.defect.status())
        else:
            log.warning(self.defect.status())
        names = {"check": (CheckMotion, "motion/check_motion"), "posj": (GetCurrentPosj, "aux_control/get_current_posj"),
                 "posx": (GetCurrentPosx, "aux_control/get_current_posx"), "tcp": (GetCurrentTcp, "tcp/get_current_tcp"),
                 "flange": (GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx"),
                 "mode": (GetRobotMode, "system/get_robot_mode"), "state": (GetRobotState, "system/get_robot_state"),
                 "force": (GetToolForce, "aux_control/get_tool_force"), "ikin": (Ikin, "motion/ikin"),
                 "line": (MoveLine, "motion/move_line"), "stop": (MoveStop, "motion/move_stop")}
        self.typ = {k: t for k, (t, _) in names.items()}
        self.cli = {k: node.create_client(t, PRE + s, callback_group=group) for k, (t, s) in names.items()}
        self.typ["grip"], self.cli["grip"] = SetCommand, node.create_client(SetCommand, "/onrobot/sendCommand", callback_group=group)
        node.create_subscription(JointState, "/onrobot_joint_states", lambda m: setattr(self, "j", m.position[0]), 5, callback_group=group)
        node.create_subscription(CameraInfo, "/camera/color/camera_info",
                                 lambda m: setattr(self, "K", np.array(m.k).reshape(3, 3)), 5, callback_group=group)
        node.create_subscription(Image, "/camera/color/image_raw", lambda m: setattr(self, "color", m), 2, callback_group=group)
        node.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", self._depth, 5, callback_group=group)

    def _depth(self, m):
        if self.depths is not None and len(self.depths) < 8:
            self.depths.append(self.bridge.imgmsg_to_cv2(m, "passthrough").astype(np.float32))

    # ---- 서비스
    def call(self, key, timeout=5.0, **kw):
        if not self.cli[key].service_is_ready() and not self.cli[key].wait_for_service(timeout_sec=2.0):
            raise Alarm("ROBOT_LINK", f"로봇 서비스가 없음 ({key}). 로봇 프로그램이 켜져 있는지 확인하세요")
        done, f = threading.Event(), self.cli[key].call_async(self.typ[key].Request(**kw))
        f.add_done_callback(lambda _: done.set())
        if not done.wait(timeout) or f.result() is None or not f.result().success:
            raise Alarm("ROBOT_LINK", f"로봇 서비스 실패 ({key})")
        return f.result()

    def halt(self):
        try:
            self.call("stop", timeout=2.0, stop_mode=2)
        except Alarm:
            self.node.get_logger().error("정지 명령 실패! 비상정지 버튼을 누르세요")

    def posx(self):
        return list(self.call("posx").task_pos_info[0].data)

    def height(self):
        return self.posx()[2]

    def xy(self):
        return tuple(self.posx()[:2])

    def ready(self):
        s, m = self.call("state").robot_state, self.call("mode").robot_mode
        if s != 1 or m != 1:
            raise Alarm("ROBOT_FAULT", f"로봇이 준비 상태가 아님 (state {s}, mode {m})")

    def start(self, hand_only=False):
        """처음 한 번: 준비 상태, TCP 길이, 손에 든 것이 없는지, 잡는 힘 20 N, 낮은 곳이면 똑바로 위로.
        hand_only: 그리퍼 버튼. 들고 있는 블록을 놓을 수 있어야 하므로 확인만 하고 움직이지 않음."""
        from paving_vision.geometry import posx_to_matrix
        self.ready()
        flange = list(self.call("flange").pos)
        off = (np.linalg.inv(posx_to_matrix(flange)) @ posx_to_matrix(self.posx()))[:3, 3]
        if np.linalg.norm(off - [0, 0, 228]) > 0.5:
            raise Alarm("CONFIG_INVALID", f"TCP 길이가 228 mm가 아님 ({off.round(1).tolist()})")
        t = time.monotonic()
        while self.j is None or self.K is None or self.color is None:
            if time.monotonic() - t > 5:
                # 12-23 chan: 어느 신호가 없는지 알려줌 (와이파이에서 컬러 원본 영상만 안 오던 경우를 구분)
                miss = [n for n, v in (("그리퍼 관절(/onrobot_joint_states)", self.j), ("카메라 정보(camera_info)", self.K),
                                       ("카메라 컬러 영상", self.color)) if v is None]
                raise Alarm("ROBOT_LINK", "신호가 없음: " + ", ".join(miss))
            time.sleep(0.05)
        if hand_only:
            return
        if 20 < self.width() < 30 or 70 < self.width() < 79:
            raise Alarm("GRIP_FAIL", f"그리퍼가 블록을 들고 있는 폭임 ({self.width():.0f} mm). 블록을 빼고 다시 시작하세요")
        for c in ["d"] * 17 + ["i"] * 8:
            self.call("grip", command=c)
            time.sleep(0.05)
        x, y, z = self.posx()[:3]               # 집거나 놓다가 정지했으면 옆 블록을 치지 않게 먼저 수직으로
        if z < travel_z(x) - 1:
            self.go([x, y, travel_z(x), *self.posx()[3:6]], 60)

    # ---- 이동
    def pose(self, p):
        return [float(p[0]), float(p[1]), float(p[2]), 131.66 + p[3], 180.0, 131.66] if len(p) == 4 else [float(v) for v in p]

    def check_line(self, pts, q=None):
        """직선 구간마다 관절이 튀거나 팔이 다 펴지지 않는지."""
        from scipy.spatial.transform import Rotation as R
        q = np.array(self.call("posj").pos) if q is None else q
        sol = int(self.call("posx").task_pos_info[0].data[6])
        for A, B in zip(pts, pts[1:]):
            ra, rb = (R.from_euler("ZYZ", v[3:6], degrees=True) for v in (A, B))
            dv = (ra.inv() * rb).as_rotvec()
            for k in np.linspace(0, 1, 7)[1:]:
                o = (ra * R.from_rotvec(dv * k)).as_euler("ZYZ", degrees=True)
                p = [*(np.array(A[:3]) * (1 - k) + np.array(B[:3]) * k), *o]
                r = np.array(self.call("ikin", pos=[float(v) for v in p], sol_space=sol, ref=0).conv_posj)
                for j in (3, 5):
                    r[j] = q[j] + (r[j] - q[j] + 180) % 360 - 180
                if np.abs(r - q).max() > 35 or abs(r[4]) < 20 or abs(r[2]) < 10 or abs(r[0]) > 90 or abs(r[5]) > 200:
                    raise Alarm("TARGET_INVALID", f"갈 수 없는 경로: {np.round(p[:3], 1).tolist()}")
                q = r
        return q

    def check_path(self, blocks):
        from paving_stock.stock_depth import RACK_CAPTURE, RACK_SLOTS
        q = self.check_line([self.posx()[:6], RACK_CAPTURE])
        for x, y in RACK_SLOTS.values():
            for rot in (4, -86):
                self.check_line([RACK_CAPTURE, self.pose((x, y, Z_HIGH, rot)), self.pose((x, y, 20, rot))], q)
        for b in blocks:
            top = self.pose((b["x"], b["y"], travel_z(b["x"]), YAW))
            self.check_line([RACK_CAPTURE, top, self.pose((b["x"], b["y"], 28, YAW))], q)

    def go(self, p, v):
        p, a = self.pose(p), self.posx()[:6]
        self.ctl.gate()
        same = max(abs(a[0] - p[0]), abs(a[1] - p[1])) < 1 and abs(a[2] - p[2]) < 40
        if not same:                            # 제자리에서 조금 오르내릴 때는 경로 계산(0.2 s)을 생략
            self.check_line([a, p])
        self.move(p, v, 2 * v, 90.0)

    def move(self, p, v, acc, w, contact=None):
        """비동기 직선 이동. 정지·일시정지를 바로 따른다. contact() 가 True 면 멈추고 True 를 돌려줌."""
        while True:
            self.ctl.gate()
            self.ready()
            k = self.speed()
            self.call("line", pos=p, vel=[max(3.0, v * k), max(3.0, w * k)], acc=[acc, 2 * w], time=0.0, radius=0.0,
                      ref=0, mode=0, blend_type=0, sync_type=1)
            t = time.monotonic()
            while True:
                if self.ctl.stop.is_set() or self.ctl.pause.is_set():
                    self.halt()
                    break
                if contact and contact():
                    self.halt()
                    self.settle()
                    return True
                time.sleep(0.004 if contact else 0.015)
                idle = self.call("check").status == 0
                if idle and np.abs(np.array(self.posx()[:3]) - p[:3]).max() < 1.0:
                    return False
                if (idle and time.monotonic() - t > 1.0) or time.monotonic() - t > 90:
                    self.halt()
                    raise Alarm("ROBOT_ERROR", f"목표에 도착하지 못함 {np.round(p[:3], 1).tolist()}")
            self.ctl.gate()                     # 정지면 여기서 끝남. 재개면 같은 목표로 다시
            self.settle()

    def settle(self):
        """정지 명령 뒤 실제로 멈출 때까지."""
        t, a = time.monotonic(), self.posx()[:3]
        while time.monotonic() - t < 2:
            time.sleep(0.1)
            b = self.posx()[:3]
            if self.call("check").status == 0 and np.abs(np.subtract(a, b)).max() < 0.05:
                return
            a = b
        raise Alarm("ROBOT_ERROR", "정지 명령 뒤에도 로봇이 멈추지 않음")

    def read_force(self):
        return np.array(self.call("force", ref=0).tool_force)[:3]

    def lower(self, p, limit, v):
        """멈추지 않고 내려가며 힘을 계속 확인. 닿아서 멈추면 True.
        움직이는 중의 힘 값에는 마찰 때문에 생긴 값이 섞이므로, 멈춘 뒤 다시 재서 힘이 남아 있을 때만 닿은 것으로 본다.
        남아 있지 않으면 나머지는 1 mm 씩 멈춰서 재며 내려간다."""
        self.ctl.sleep(0.3)
        f0, h, seen = np.mean([self.read_force() for _ in range(4)], 0), [], [time.monotonic(), None]

        def contact():
            f, now = self.read_force(), time.monotonic()
            if seen[1] is None or np.any(f != seen[1]):
                seen[:] = [now, f]
            elif now - seen[0] > 0.3:           # 힘 값이 안 바뀌면 닿아도 모르므로 멈춤
                self.halt()
                raise Alarm("ROBOT_LINK", "내려가는 중 힘 값이 들어오지 않아 멈춤")
            h.append(float(np.abs(f - f0).max()))
            self.force = float(np.median(h[-3:]))
            return self.force > limit
        def still():
            self.ctl.sleep(0.15)                # 힘 값은 0.1 s 마다 바뀜
            f = []
            for _ in range(3):
                f.append(self.read_force() - f0)
                self.ctl.sleep(0.06)
            return np.mean(f, 0)
        x, y, z1, rot = p
        a, end = np.array(self.posx()[:3]), np.array([x, y, z1], float)
        try:
            if not self.move(self.pose(p), v, 60.0, 20.0, contact):
                return False
            f, at, moving = still(), np.array(self.posx()[:3]), self.force
            real = np.abs(f).max() > 0.75 * limit
            self.node.get_logger().info(f"힘 감지 {at.round(1).tolist()} (목표 {end.round(1).tolist()}): 움직일 때 {moving:.1f} N, "
                                        f"멈춘 뒤 {f.round(1).tolist()} N -> {'닿음' if real else '닿지 않음, 1 mm 씩 계속'}")
            left = float(np.linalg.norm(end - at))
            step = (end - a) / max(1e-9, np.linalg.norm(end - a))
            while not real and left > 1e-6:
                left = max(0.0, left - 1.0)
                self.move(self.pose((*(end - step * left), rot)), v, 60.0, 20.0)
                f = still()
                self.force = float(np.abs(f).max())
                if self.force > limit:
                    self.node.get_logger().info(f"닿음 {np.round(self.posx()[:3], 1).tolist()}: {f.round(1).tolist()} N")
                    real = True
            return bool(real)
        finally:
            self.force = 0.0

    # ---- 그리퍼
    def width(self):
        return float(2 * (np.cos(self.j + 0.76794) * 55 - 14.4 + 108.505 * np.cos(1.41371)) - 7.3)

    def grip_start(self, w):
        """기다리지 않고 명령만 (이동하면서 벌리기)."""
        self.ctl.gate()
        self.call("grip", command="c" if w == "close" else str(int(w * 10)))

    def grip(self, w):
        self.grip_start(w)
        t, h = time.monotonic(), [self.width()]
        while time.monotonic() - t < 8:
            time.sleep(0.1)
            h.append(self.width())
            there = abs(h[-1] - h[0]) > 3 if w == "close" else abs(h[-1] - w) < 9
            if len(h) > 5 and max(h[-5:]) - min(h[-5:]) < 0.3 and (there or time.monotonic() - t > 1.5):
                break
        return h[-1]

    # ---- 카메라
    def grab(self):
        self.ctl.sleep(0.5)
        self.depths, t = [], time.monotonic()
        while len(self.depths) < 8:
            self.ctl.gate()
            if time.monotonic() - t > 5:
                raise Alarm("PROBE_TIMEOUT", "카메라 깊이 영상이 들어오지 않음")
            time.sleep(0.02)
        return self.depths, self.bridge.imgmsg_to_cv2(self.color, "bgr8"), self.posx()[:6]

    def scan(self):
        from paving_stock.stock_depth import RACK_CAPTURE, measure_rack, posx_to_T
        from paving_task.eyes import add_defect
        self.go(RACK_CAPTURE, 250)
        depths, bgr, tcp = self.grab()
        K = self.K
        K = (K[0, 0], K[1, 1], K[0, 2], K[1, 2])
        slots = measure_rack(depths, bgr, K, tcp, self.g2c)[0]
        return add_defect(slots, self.defect, bgr, K, posx_to_T(tcp) @ self.g2c)

    def view(self, area="upper"):
        self.go([*PL.BEDS[area]["view"], Z_HIGH, *VIEW_ORI], 250)

    def check_bed(self, area, blocks, measure):
        """(앞에서부터 이미 놓인 블록 수, measure 면 벽을 재서 (양 끝 벽 X, +Y 벽, -Y 벽) 아니면 None)."""
        from paving_stock.stock_depth import median_depth, points_in_base, posx_to_T
        self.view(area)
        depths, bgr, tcp = self.grab()
        T, K = posx_to_T(tcp) @ self.g2c, self.K
        depth = median_depth(depths)
        P = points_in_base(depth, (K[0, 0], K[1, 1], K[0, 2], K[1, 2]), T)
        occ = [PL.occupied(P, depth > 0, b, GRAVEL) for b in blocks]
        if None in occ:
            b = blocks[occ.index(None)]
            raise Alarm("TARGET_INVALID", f"X {b['x']:.0f}, Y {b['y']:.0f} 자리가 카메라에 안 보임")
        n = PL.filled(occ)
        if n is None or (n and not measure):    # 작업 중 이어 하기인데 다음 자리가 차 있거나, 순서와 다르게 놓임
            b = blocks[max(i for i, o in enumerate(occ) if o)]
            raise Alarm("TARGET_INVALID", f"X {b['x']:.0f}, Y {b['y']:.0f} 자리에 이미 블록이나 물건이 있음. 치우고 다시 시작하세요")
        for b in blocks[:n]:
            h = PL.top(P, depth > 0, b)
            if not GRAVEL + 11 < h < 44:
                raise Alarm("TARGET_INVALID", f"X {b['x']:.0f}, Y {b['y']:.0f} 자리의 블록 높이가 {h:.0f} mm (정상 37~42). 눌러 넣거나 빼 주세요")
        if not measure:
            return n, None
        if area == "lower":
            ends, hi, lo = PL.measure_lower(bgr, K, T, GRAVEL) or (None, None, None)
        else:
            ends, hi, lo = PL.measure_bed_x(bgr, K, T, GRAVEL), None, None
        if n and (ends is None or max(abs(a - b) for a, b in zip(ends, PL.BEDS[area]["x"])) > 2):
            return n, None                      # 놓인 블록에 가려 벽을 못 재면 전에 잰 자리를 씀
        if ends is None:
            raise Alarm("TARGET_INVALID", f"{PL.NAMES[area]}의 벽을 카메라로 찾지 못함")
        if max(abs(a - b) for a, b in zip(ends, PL.BEDS[area]["x"])) > 6:
            raise Alarm("TARGET_INVALID", f"인도 벽이 옮겨진 것 같음 (X {ends[0]:.1f} ~ {ends[1]:.1f}). 위치를 다시 재야 함")
        return n, (ends, hi, lo)
