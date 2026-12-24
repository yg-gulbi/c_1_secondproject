"""Read-only robot/gripper/camera check. Calls get_*/check_* services only."""
import os, time, numpy as np, rclpy
from dsr_msgs2 import srv
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, PointCloud2, Image
from paving_flatten import gripper
OUT = os.path.expanduser("~/c1_logs/session_prep")
rclpy.init(); n = Node("prep_query"); R = "/dsr01/dsr_controller2/"
def ask(kind, path, **kw):
    c = n.create_client(kind, R + path)
    if not c.wait_for_service(timeout_sec=5): print("NO SERVICE", path); return None
    t = time.monotonic(); f = c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    r = f.result() if f.done() else None
    print(f"{path}: {(time.monotonic()-t)*1000:.0f} ms ->", r); return r
tcp = ask(srv.GetCurrentTcp, "tcp/get_current_tcp")
ask(srv.GetCurrentTool, "tool/get_current_tool")
ask(srv.GetRobotMode, "system/get_robot_mode"); ask(srv.GetRobotState, "system/get_robot_state")
ask(srv.GetRobotSystem, "system/get_robot_system"); ask(srv.GetRobotSpeedMode, "system/get_robot_speed_mode")
ask(srv.GetLastAlarm, "system/get_last_alarm"); ask(srv.CheckMotion, "motion/check_motion")
ask(srv.GetCurrentPosj, "aux_control/get_current_posj")
x = ask(srv.GetCurrentPosx, "aux_control/get_current_posx")
fl = ask(srv.GetCurrentToolFlangePosx, "aux_control/get_current_tool_flange_posx")
ask(srv.GetToolForce, "aux_control/get_tool_force")
if x and fl:
    p = np.array(x.task_pos_info[0].data[:6]); f = np.array(list(fl.pos))
    print("TCP posx", p.round(2), "flange", f.round(2))
    print("flange->TCP distance mm", round(float(np.linalg.norm(p[:3]-f[:3])), 3), "| diff from 228 model mm", round(float(np.linalg.norm(p[:3]-np.array(gripper.from_flange(list(f)))[:3])), 3))
got = {"hand": [], "cloud": [], "img": None}
n.create_subscription(JointState, "/onrobot_joint_states", lambda m: got["hand"].append((time.monotonic(), m.position[0])), 5)
n.create_subscription(PointCloud2, "/camera/depth/color/points", lambda m: got["cloud"].append((time.monotonic(), m.width*m.height)), qos_profile_sensor_data)
n.create_subscription(Image, "/camera/color/image_raw", lambda m: got.__setitem__("img", m), qos_profile_sensor_data)
end = time.monotonic() + 10
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.1)
for k in ("hand", "cloud"):
    t = np.array([a for a, _ in got[k]])
    print(k, "messages", len(t), "rate Hz", round((len(t)-1)/(t[-1]-t[0]), 2) if len(t) > 1 else None, "max gap s", round(float(np.diff(t).max()), 3) if len(t) > 1 else None)
if got["cloud"]: print("points per cloud", got["cloud"][-1][1])
if got["hand"]:
    q = np.array([p for _, p in got["hand"]]); w = 2*(np.cos(q+0.76794)*55-14.4+108.505*np.cos(1.41371))-7.3
    print("gripper joint", q.min(), q.max(), "width mm min/max", w.min().round(2), w.max().round(2))
if got["img"] is not None:
    import cv2; m = got["img"]; a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width*3].reshape(m.height, m.width, 3)
    cv2.imwrite(OUT + "/view.png", a[..., ::-1] if m.encoding == "rgb8" else a); print("saved view.png", m.encoding, a.shape)
n.destroy_node(); rclpy.shutdown()
