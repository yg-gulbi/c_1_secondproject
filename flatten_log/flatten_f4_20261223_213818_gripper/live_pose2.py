"""읽기 전용: 로봇이 움직이는 중이어도 비교되도록 노드 조회를 로봇 조회 앞뒤로 끼운다."""
import json, sys, time
import numpy as np, rclpy
from dsr_msgs2.srv import GetCurrentPosx, GetCurrentTcp
from paving_flatten.height_map import posx_to_matrix as M
from paving_flatten.height_map_node import HeightMapNode
rclpy.init(args=['--ros-args', '-p', 'topic:=/flatten_unused', '-p', f'out:={sys.argv[1]}/live_out', '-p', f'site:={sys.argv[2]}']); n = HeightMapNode()
def client(t, name):
    c = n.create_client(t, n.robot + name); assert c.wait_for_service(timeout_sec=8), name; return c
ct, cp = client(GetCurrentTcp, '/tcp/get_current_tcp'), client(GetCurrentPosx, '/aux_control/get_current_posx')
def call(c, r):
    f = c.call_async(r); rclpy.spin_until_future_complete(n, f, timeout_sec=5); return f.result()
name = call(ct, GetCurrentTcp.Request()).info; rows = []
for _ in range(12):
    a = n.read_pose(); r = list(call(cp, GetCurrentPosx.Request(ref=0)).task_pos_info[0].data)[:6]; b = n.read_pose()
    A, B, R = M(a), M(b), M(r); moved = float(np.linalg.norm(A[:3, 3] - B[:3, 3])); mid = (A[:3, 3] + B[:3, 3]) / 2
    rows.append(dict(moved=round(moved, 3), pos_diff=round(float(np.linalg.norm(R[:3, 3] - mid)), 3), axis_deg=round(float(np.degrees(np.arccos(np.clip(((A[:3, 2] + B[:3, 2]) / 2) @ R[:3, 2], -1, 1)))), 3), z=round(r[2], 2))); time.sleep(.3)
print(time.strftime('%F %T'), 'TCP', name); [print(json.dumps(q)) for q in rows]
still = [q for q in rows if q['moved'] <= 0.05]; print('멈춰 있던 조회', len(still), '번, 위치 차이 최대', max((q['pos_diff'] for q in still), default=None), 'mm, 축 방향 차이 최대', max((q['axis_deg'] for q in still), default=None), '도')
