"""F7-8: 두산 가상 로봇으로 pick_test 를 여러 번 끝까지 실행한다. 스크래퍼는 매번 다르게 틀어 놓는다. 영상은 가상 로봇의 지금 자세에서 그린다. 도메인 99, 이 PC 안에서만.
python3 virtual_pick.py 폴더 횟수"""
import builtins, json, os, sys, threading, time
assert os.environ["ROS_DOMAIN_ID"] == "99" and '"lo"' in open(os.environ["CYCLONEDDS_URI"][7:]).read(), "이 PC 안에서만 실행"
sys.path[:0] = [os.path.expanduser("~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten/test")]
import numpy as np, rclpy
from dsr_msgs2 import srv as S
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
import test_pick_node as t
from paving_flatten import grasp, pick_node, stroke_node
out, times = sys.argv[1], int(sys.argv[2]); os.makedirs(out)
class Virtual(t.Dock):
    name, robot, hand, images, depths, info = "virtual_pick", "/v/robot", "/v/hand", "/v/image", "/v/depth", "/v/info"
    def serve(self):
        g, self.trace, self.sent, self.was = ReentrantCallbackGroup(), [], [], None
        for kind, path in ((S.GetCurrentTcp, "tcp/get_current_tcp"), (S.GetRobotMode, "system/get_robot_mode"), (S.GetRobotState, "system/get_robot_state"), (S.GetCurrentPosx, "aux_control/get_current_posx"),
                           (S.GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx"), (S.GetToolForce, "aux_control/get_tool_force"), (S.GetCurrentPosj, "aux_control/get_current_posj"),
                           (S.GetJointTorque, "aux_control/get_joint_torque"), (S.GetExternalTorque, "aux_control/get_external_torque"), (S.CheckMotion, "motion/check_motion"), (S.MoveLine, "motion/move_line"), (S.MoveStop, "motion/move_stop")):
            c = self.create_client(kind, "/dsr01/dsr_controller2/" + path, callback_group=g)
            async def relay(q, r, c=c, path=path):
                if path.startswith("motion/move"): self.sent.append([time.time(), path, list(getattr(q, "pos", []))])
                r = await c.call_async(q)
                if path.endswith("flange_posx"): r.pos = self.flange()          # 에뮬레이터는 플랜지의 각도만 틀리게 준다. 실제 로봇은 맞다
                return r
            self.create_service(kind, f"{self.robot}/{path}", relay, callback_group=g)
            if path.endswith("current_posx"): self.where = c
        self.create_timer(0.02, self.watch, callback_group=g)
    async def watch(self):
        r = await self.where.call_async(S.GetCurrentPosx.Request()); q = [float(v) for v in r.task_pos_info[0].data[:6]]
        self.trace.append([time.time(), *q, self.width]); self.see(q)
    def on_color(self):
        still, self.was = self.was is not None and np.abs(np.subtract(self.was, self.pose)).max() < 0.02, list(self.pose)
        if self.drawn and np.abs(np.subtract(self.drawn[0], self.pose)).max() < 0.02: self.pose = list(self.drawn[0])
        if still: super().on_color()
grasp.find.__defaults__ = (t.grasp.find.__defaults__[0] and (0.0, 0.0, 0.0), True)
np.save(out + "/he.npy", t.HANDEYE)
args = ["robot:=/v/robot", "gripper:=/v/hand", "image:=/v/image", "depth:=/v/depth", "info:=/v/info", "frames:=5", "timeout:=60.0", f"handeye:={out}/he.npy", f"pick:={t.PICK}", f"out:={out}/node"]
rclpy.init(args=["--ros-args", *(x for a in args for x in ("-p", a))]); stroke_node.rclpy.init = lambda **_: None; stroke_node.rclpy.try_shutdown = lambda: None
builtins.input = lambda text: "y"; w, ex, rng, rows = Virtual(), SingleThreadedExecutor(), np.random.default_rng(7), []; ex.add_node(w); threading.Thread(target=ex.spin, daemon=True).start(); time.sleep(3)
for i in range(times):
    corner = [(5, 5, 5), (-5, -5, -5), (5, -5, -5), (-5, 5, 5)]; w.truth = tuple(map(float, corner[i] if i < 4 else rng.uniform(-5, 5, 3))); [time.sleep(.1) for _ in range(300) if w.painter and w.painter.is_alive()]; w.drawn, w.at, w.got, w.width = None, None, False, 80.0; began, k = time.time(), len(w.trace)
    code = pick_node.main(); path = np.array(w.trace[k:]); low = ((np.linalg.norm(np.diff(path[:, 1:3], axis=0), axis=1) > .1) & (path[1:, 3] < 181)).sum()
    rows.append(dict(move=w.truth, code=code, got=bool(w.got), off=None if w.at is None else [float(v) for v in w.at], seconds=time.time() - began, low_sideways=int(low), end=path[-1, 1:7].tolist()))
    print(f"{i + 1}번 틀어 놓은 양 {np.round(w.truth, 1).tolist()} 종료 {code} 잡음 {w.got} 홈 가운데에서 벗어남 (좌우, 앞뒤, 높이 mm, 도) {None if w.at is None else np.round(w.at, 2).tolist()} {rows[-1]['seconds']:.0f}초 낮은 곳 옆이동 {low}", flush=True)
json.dump(dict(rows=rows, sent=w.sent), open(out + "/world.json", "w"), ensure_ascii=False, indent=1); np.savez_compressed(out + "/trace.npz", trace=np.array(w.trace))
print("합계", sum(r["code"] == 0 and r["got"] for r in rows), "/", times, flush=True); os._exit(0 if all(r["code"] == 0 and r["got"] for r in rows) else 1)
