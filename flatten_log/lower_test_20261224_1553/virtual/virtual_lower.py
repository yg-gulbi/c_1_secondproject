"""F8-9: 두산 가상 로봇으로 lower_test 를 끝까지 실행한다. 색 영상은 가상 로봇의 지금 자세에서 그리고, 작업자의 답은 실제(가상) 간격으로 대신한다. 도메인 99, 이 PC 안에서만.
python3 virtual_lower.py 폴더"""
import builtins, json, os, sys, threading, time
assert os.environ["ROS_DOMAIN_ID"] == "99" and '"lo"' in open(os.environ["CYCLONEDDS_URI"][7:]).read(), "이 PC 안에서만 실행"
T = os.path.expanduser("~/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten/test"); sys.path[:0] = [T]
import numpy as np, rclpy
from dsr_msgs2 import srv as S
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
import test_lower_node as t
from paving_flatten import lower_node, stroke_node
out = sys.argv[1]; os.makedirs(out)
class Virtual(t.Scene):
    name, robot, hand, points, images, info = "virtual_lower", "/v/robot", "/v/hand", "/v/points", "/v/image", "/v/info"
    def serve(self):
        g, self.trace, self.sent, self.was = ReentrantCallbackGroup(), [], [], None
        for kind, path in ((S.GetCurrentTcp, "tcp/get_current_tcp"), (S.GetRobotMode, "system/get_robot_mode"), (S.GetRobotState, "system/get_robot_state"), (S.GetCurrentPosx, "aux_control/get_current_posx"),
                           (S.GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx"), (S.GetToolForce, "aux_control/get_tool_force"), (S.GetCurrentPosj, "aux_control/get_current_posj"),
                           (S.GetJointTorque, "aux_control/get_joint_torque"), (S.GetExternalTorque, "aux_control/get_external_torque"), (S.CheckMotion, "motion/check_motion"), (S.MoveLine, "motion/move_line"), (S.MoveStop, "motion/move_stop")):
            c = self.create_client(kind, "/dsr01/dsr_controller2/" + path, callback_group=g)
            async def relay(q, r, c=c, path=path):
                if path.startswith("motion/move"): self.sent.append([time.time(), path, list(getattr(q, "pos", []))]); self.calls.append(("line", list(getattr(q, "pos", []))))
                r = await c.call_async(q)
                if path.endswith("flange_posx"): r.pos = self.flange()          # 에뮬레이터는 플랜지의 각도만 틀리게 준다. 실제 로봇은 맞다
                return r
            self.create_service(kind, f"{self.robot}/{path}", relay, callback_group=g)
            if path.endswith("current_posx"): self.where = c
        self.create_timer(0.02, self.watch, callback_group=g)
    async def watch(self):
        r = await self.where.call_async(S.GetCurrentPosx.Request()); q = [float(v) for v in r.task_pos_info[0].data[:6]]
        self.trace.append([time.time(), *q, self.deep()]); self.see(q)
    def on_color(self):
        still, self.was = self.was is not None and np.abs(np.subtract(self.was, self.pose)).max() < 0.02, list(self.pose)
        if still: super().on_color()
np.save(out + "/he.npy", t.HANDEYE); json.dump(t.BED, open(out + "/bed.json", "w"))
args = ["robot:=/v/robot", "gripper:=/v/hand", "image:=/v/image", "info:=/v/info", "frames:=5", f"handeye:={out}/he.npy", "area:=lower", f"site:={t.PKG}/config/site.json", f"bed:={out}/bed.json", f"out:={out}/node"]
rclpy.init(args=["--ros-args", *(x for a in args for x in ("-p", a))]); stroke_node.rclpy.init = lambda **_: None; stroke_node.rclpy.try_shutdown = lambda: None
w, ex, asked = Virtual(), SingleThreadedExecutor(), []; ex.add_node(w); threading.Thread(target=ex.spin, daemon=True).start(); time.sleep(3)
if len(sys.argv) > 2:                                                    # 세계만 켜 두고 다른 창에서 ros2 run 으로 실행한다
    print("준비됨", flush=True)
    try: threading.Event().wait()
    except KeyboardInterrupt: print("실제 간격", w.gaps().round(2).tolist(), "보낸 이동", len(w.sent), flush=True); os._exit(0)
def human(text):
    got = "y"
    if "벽과 날 사이" in text: got = f"{w.gaps()[[n in text for n in lower_node.WALLS].index(True)]:.2f}"
    elif "모서리" in text: got = f"{lower_node.CORNER - w.deep():.2f}"
    asked.append(dict(time=time.time(), text=text.strip(), answer=got, deep=float(w.deep()), gaps=w.gaps().tolist())); return got
builtins.input = human; print(time.strftime("%F %T"), "시작", flush=True); began = time.time(); code = lower_node.main(); print(time.strftime("%F %T"), f"끝 code={code} {time.time() - began:.0f}초", flush=True)
json.dump(dict(asked=asked, sent=w.sent), open(out + "/world.json", "w"), ensure_ascii=False, indent=1); np.savez_compressed(out + "/trace.npz", trace=np.array(w.trace)); os._exit(code)
