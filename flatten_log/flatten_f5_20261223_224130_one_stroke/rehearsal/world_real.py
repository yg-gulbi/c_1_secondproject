"""F5-13: 가상 로봇 + 20:47 에 찍은 실제 자갈 지도. 토픽과 카메라 좌표 이름은 실제와 같게 한다. 가상 로봇의 플랜지 각도만 고쳐 /v/robot 으로 전달한다. 도메인 99, 이 PC 안에서만."""
import os, sys
E = os.path.expanduser('~/cobot2_ws/log/emulator_20261223_223447'); src = open(E + '/virtual_world.py').read()
import numpy as np
Z = np.load(os.path.expanduser('~/cobot2_ws/log/live_height_20261223_204703/bed_map.npz'))['z']
src = src.replace("'/v/hand', '/v/points'", "'/onrobot', '/camera/depth/color/points'").replace("z = sim.terrain(np.random.default_rng(seed), mean); w = Virtual(", "z = REAL; w = Virtual(").replace("ex = SingleThreadedExecutor(); ex.add_node(w)", "link(w); ex = SingleThreadedExecutor(); ex.add_node(w)")
assert 'REAL' in src and 'link(w)' in src and "'/onrobot'" in src
def link(w):                                                          # 실제 카메라의 좌표 이름에서 시험용 좌표로 잇는다
    from geometry_msgs.msg import TransformStamped
    a, b = TransformStamped(), TransformStamped(); a.header.frame_id, a.child_frame_id, a.transform.rotation.w = 'camera_color_optical_frame', 'f5_color', 1.0; b.header.frame_id, b.child_frame_id, b.transform.rotation.w = 'f5_color', 'f5_depth', 1.0; w.caster.sendTransform([a, b])
g = {'__name__': '__main__', 'REAL': Z, 'link': link}
src = src.replace("rclpy.init(); ", "world.HANDEYE = np.load(os.path.expanduser('~/c1_logs/T_gripper2camera.npy')); rclpy.init(); ", 1)
exec(compile(src, 'virtual_world.py', 'exec'), g)
