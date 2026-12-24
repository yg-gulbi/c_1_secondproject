"""읽기 전용. 조회 서비스와 토픽만 받는다. 로봇 명령 없음."""
import json, os, sys, time
import cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
from dsr_msgs2.srv import GetCurrentPosx, GetCurrentToolFlangePosx, GetCurrentTcp, GetCurrentTool, GetRobotMode, GetRobotState
D = os.environ['D']; N = 12; LIMIT = 30
say = lambda *a: print(time.strftime('%H:%M:%S'), *a, flush=True)
rclpy.init(); n = rclpy.create_node('flatten_live_height'); B = '/dsr01/dsr_controller2/'
def call(t, name, **k):
    c = n.create_client(t, B + name)
    if not c.wait_for_service(timeout_sec=8): say('서비스 없음', name); return None
    f = c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n, f, timeout_sec=5); return f.result()
def pose():
    r = call(GetCurrentPosx, 'aux_control/get_current_posx', ref=0); return list(r.task_pos_info[0].data) if r else None
js = []; n.create_subscription(JointState, '/dsr01/joint_states', lambda m: js.append((time.time(), list(m.name), list(m.position), list(m.velocity), list(m.effort))), Q)
out = {'start': time.strftime('%F %T'), 'posx_before': pose()}
r = call(GetCurrentToolFlangePosx, 'aux_control/get_current_tool_flange_posx', ref=0); out['flange'] = list(r.pos) if r else None
r = call(GetCurrentTcp, 'tcp/get_current_tcp'); out['tcp'] = r.info if r else None
r = call(GetCurrentTool, 'tool/get_current_tool'); out['tool'] = r.info if r else None
r = call(GetRobotMode, 'system/get_robot_mode'); out['mode'] = r.robot_mode if r else None
r = call(GetRobotState, 'system/get_robot_state'); out['state'] = r.robot_state if r else None
say(json.dumps(out, ensure_ascii=False))
info, fr, col = [], [], []
s1 = n.create_subscription(CameraInfo, '/camera/aligned_depth_to_color/camera_info', lambda m: info or info.append(m), Q)
s2 = n.create_subscription(CompressedImage, '/camera/aligned_depth_to_color/image_raw/compressedDepth', lambda m: fr.append(m) if len(fr) < N else None, Q)
t = time.time()
while (len(fr) < N or not info) and time.time() - t < LIMIT: rclpy.spin_once(n, timeout_sec=.2)
out['depth_seconds'] = round(time.time() - t, 1); n.destroy_subscription(s2); n.destroy_subscription(s1); say('깊이', len(fr), '장', out['depth_seconds'], '초')
s3 = n.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', lambda m: col or col.append(m), Q); t = time.time()
while not col and time.time() - t < 15: rclpy.spin_once(n, timeout_sec=.2)
n.destroy_subscription(s3); out['posx_after'] = pose(); out['frames'] = len(fr)
if info: out['info'] = {'frame': info[0].header.frame_id, 'size': [info[0].width, info[0].height], 'k': list(info[0].k), 'd': list(info[0].d)}
if col: open(D + '/color.jpg', 'wb').write(bytes(col[0].data)); out['color_stamp'] = col[0].header.stamp.sec + col[0].header.stamp.nanosec * 1e-9
if fr:
    z = [cv2.imdecode(np.frombuffer(b[b.find(b'\x89PNG'):], np.uint8), cv2.IMREAD_UNCHANGED) for b in (bytes(m.data) for m in fr)]
    out |= {'format': fr[0].format, 'stamps': [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in fr], 'depth_dtype': str(z[0].dtype), 'valid_ratio': float(np.mean([(a > 0).mean() for a in z]))}
    np.savez_compressed(D + '/depth.npz', depth=np.array(z))
if js:
    P = np.array([j[2] for j in js]); out['joints'] = {'name': js[0][1], 'n': len(js), 'move_deg': np.degrees(np.ptp(P, 0)).round(4).tolist(), 'position_deg': np.degrees(P[-1]).round(3).tolist(), 'effort_mean': np.mean([j[4] for j in js], 0).round(3).tolist() if js[0][4] else None}
    np.savez_compressed(D + '/joint_states.npz', t=[j[0] for j in js], position=P, velocity=[j[3] for j in js], effort=[j[4] for j in js])
out['end'] = time.strftime('%F %T'); json.dump(out, open(D + '/live.json', 'w'), ensure_ascii=False, indent=1); say(json.dumps(out, ensure_ascii=False))
