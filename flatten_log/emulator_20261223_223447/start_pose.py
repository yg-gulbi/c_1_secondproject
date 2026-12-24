"""가상 로봇을 20:47 에 찍은 자세로 옮긴다. 도메인 99, 가상 로봇 전용."""
import os, time
assert os.environ['ROS_DOMAIN_ID'] == '99' and 'lo' in open(os.environ['CYCLONEDDS_URI'][7:]).read(), '이 PC 안에서만 실행'
import rclpy
from dsr_msgs2 import srv as S
rclpy.init(); n = rclpy.create_node('start_pose')
def ask(kind, path, /, **kw):
    c = n.create_client(kind, '/dsr01/dsr_controller2/' + path); assert c.wait_for_service(timeout_sec=5), path
    f = c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n, f, timeout_sec=30); return f.result()
print(time.strftime('%F %T'), '이동', ask(S.MoveJoint, 'motion/move_joint', pos=[-21.386, 37.004, 26.924, 0.307, 116.135, -21.147], vel=60., acc=60.).success, 'TCP', ask(S.GetCurrentTcp, 'tcp/get_current_tcp').info,
      '모드', ask(S.GetRobotMode, 'system/get_robot_mode').robot_mode, '자세', [round(v, 2) for v in ask(S.GetCurrentPosx, 'aux_control/get_current_posx').task_pos_info[0].data], flush=True)
rclpy.shutdown()
