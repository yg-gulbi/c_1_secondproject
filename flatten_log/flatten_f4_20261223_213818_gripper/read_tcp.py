"""읽기 전용: 로봇의 기준점(TCP) 이름, 플랜지 자세, 기준점 자세만 조회한다. 움직이거나 설정하지 않는다."""
import json, sys, time
import numpy as np, rclpy
from scipy.spatial.transform import Rotation as R
from dsr_msgs2.srv import GetCurrentPosx, GetCurrentTcp, GetCurrentToolFlangePosx, GetRobotMode, GetRobotState
rclpy.init(); n = rclpy.create_node('flatten_read_tcp'); B = '/dsr01/dsr_controller2/'
def call(t, name, **k):
    c = n.create_client(t, B + name)
    if not c.wait_for_service(timeout_sec=8): return None
    f = c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n, f, timeout_sec=5); return f.result()
o = {'time': time.strftime('%F %T')}
r = call(GetCurrentTcp, 'tcp/get_current_tcp'); o['tcp_name'] = r.info if r else None
f = call(GetCurrentToolFlangePosx, 'aux_control/get_current_tool_flange_posx', ref=0); p = call(GetCurrentPosx, 'aux_control/get_current_posx', ref=0)
if f and p:
    f, p = list(f.pos)[:6], list(p.task_pos_info[0].data)[:6]
    o |= {'flange': np.round(f, 2).tolist(), 'posx': np.round(p, 2).tolist(), 'offset_in_flange': np.round(R.from_euler('ZYZ', f[3:], degrees=True).inv().apply(np.subtract(p[:3], f[:3])), 2).tolist()}
r = call(GetRobotMode, 'system/get_robot_mode'); o['mode'] = r.robot_mode if r else None
r = call(GetRobotState, 'system/get_robot_state'); o['state'] = r.robot_state if r else None
print(json.dumps(o, ensure_ascii=False))
