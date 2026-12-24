"""읽기 전용: 노드의 read_pose 가 로봇이 스스로 알려 주는 그리퍼 자세와 같은지 본다. 움직이거나 설정하지 않는다."""
import json, sys, time
import numpy as np, rclpy
from dsr_msgs2.srv import GetCurrentPosx, GetCurrentTcp
from paving_flatten.height_map_node import HeightMapNode
rclpy.init(args=['--ros-args', '-p', 'topic:=/flatten_unused', '-p', f'out:={sys.argv[1]}/live_out', '-p', f'site:={sys.argv[2]}']); n = HeightMapNode()
def call(t, name, **k):
    c = n.create_client(t, n.robot + name); assert c.wait_for_service(timeout_sec=8), name
    f = c.call_async(t.Request(**k)); rclpy.spin_until_future_complete(n, f, timeout_sec=5); return f.result()
name = call(GetCurrentTcp, '/tcp/get_current_tcp').info; mine = n.read_pose(); robot = list(call(GetCurrentPosx, '/aux_control/get_current_posx', ref=0).task_pos_info[0].data)[:6]
print(json.dumps({'time': time.strftime('%F %T'), 'robot_tcp': name, 'read_pose': np.round(mine, 3).tolist(), 'robot_posx': np.round(robot, 3).tolist(), 'difference': np.round(np.subtract(mine, robot), 3).tolist()}, ensure_ascii=False))
