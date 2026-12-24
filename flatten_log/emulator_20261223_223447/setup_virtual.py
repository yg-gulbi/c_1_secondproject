"""가상 로봇에 TCP(GripperDA_v1, 228 mm)를 만들고 20:47 에 찍은 자세로 옮긴다. 도메인 99, 가상 로봇 전용."""
import os, sys, time
assert os.environ['ROS_DOMAIN_ID'] == '99' and 'lo' in open(os.environ['CYCLONEDDS_URI'][7:]).read(), '이 PC 안에서만 실행'
import rclpy
from dsr_msgs2 import srv as S
rclpy.init(); n = rclpy.create_node('setup_virtual'); P = '/dsr01/dsr_controller2/'
def ask(kind, path, /, **kw):
    c = n.create_client(kind, P + path); assert c.wait_for_service(timeout_sec=10), path
    f = c.call_async(kind.Request(**kw)); rclpy.spin_until_future_complete(n, f, timeout_sec=60); return f.result()
print(time.strftime('%F %T'))
print('수동', ask(S.SetRobotMode, 'system/set_robot_mode', robot_mode=0).success)
print('TCP 만들기', ask(S.ConfigCreateTcp, 'tcp/config_create_tcp', name='GripperDA_v1', pos=[0., 0., 228., 0., 0., 0.]).success)
print('TCP 고르기', ask(S.SetCurrentTcp, 'tcp/set_current_tcp', name='GripperDA_v1').success)
print('자동', ask(S.SetRobotMode, 'system/set_robot_mode', robot_mode=1).success); time.sleep(1)
print('이동', ask(S.MoveJoint, 'motion/move_joint', pos=[-21.386, 37.004, 26.924, 0.307, 116.135, -21.147], vel=60., acc=60.).success)
print('TCP 이름', ask(S.GetCurrentTcp, 'tcp/get_current_tcp').info)
print('TCP 자세', [round(v, 2) for v in ask(S.GetCurrentPosx, 'aux_control/get_current_posx', ref=0).task_pos_info[0].data])
print('플랜지  ', [round(v, 2) for v in ask(S.GetCurrentToolFlangePosx, 'aux_control/get_current_tool_flange_posx', ref=0).pos], '(20:47 실제: 539.22, -206.15, 502.70, 148.21, 179.94, 148.72)')
c = {s: n.create_client(k, P + s) for k, s in ((S.GetToolForce, 'aux_control/get_tool_force'), (S.GetCurrentPosj, 'aux_control/get_current_posj'), (S.GetJointTorque, 'aux_control/get_joint_torque'), (S.GetExternalTorque, 'aux_control/get_external_torque'), (S.CheckMotion, 'motion/check_motion'))}
for x in c.values(): x.wait_for_service()
for s, x in c.items():
    t = time.perf_counter()
    for _ in range(50): f = x.call_async(x.srv_type.Request()); rclpy.spin_until_future_complete(n, f)
    print(f'{s}: 한 번에 {(time.perf_counter() - t) * 20:.1f} ms')
rclpy.shutdown()
