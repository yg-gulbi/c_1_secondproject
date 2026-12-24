"""가상 로봇이 알려 주는 플랜지 자세와 TCP 자세를 여러 자세에서 비교한다."""
import os, time, rclpy
assert os.environ['ROS_DOMAIN_ID'] == '99'
from dsr_msgs2 import srv as S
rclpy.init(); n = rclpy.create_node('flange_check'); P = '/dsr01/dsr_controller2/'; C = {}
def ask(kind, path, /, **kw):
    c = C.setdefault(path, n.create_client(kind, P + path)) if path not in C else C[path]; assert c.wait_for_service(timeout_sec=10), path
    f = c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n, f, timeout_sec=60); return f.result()
print(time.strftime('%F %T'))
for q in ([-21.386, 37.004, 26.924, 0.307, 116.135, -21.147], [-10.7097, 47.4238, 41.6872, 0.2899, 91.8697, -100.5], [0, 0, 90, 0, 90, 0]):
    ask(S.MoveJoint, 'motion/move_joint', pos=[float(v) for v in q], vel=60., acc=60.); time.sleep(1.0)
    for k in range(2):
        for ref in (0, 2):
            f = ask(S.GetCurrentToolFlangePosx, 'aux_control/get_current_tool_flange_posx', ref=ref)
            print('ref', ref, '플랜지', [round(v, 2) for v in f.pos], f.success)
        x = ask(S.GetCurrentPosx, 'aux_control/get_current_posx', ref=0); print('      TCP   ', [round(v, 2) for v in x.task_pos_info[0].data], [round(v, 1) for v in ask(S.GetCurrentPosj, 'aux_control/get_current_posj').pos])
rclpy.shutdown()
