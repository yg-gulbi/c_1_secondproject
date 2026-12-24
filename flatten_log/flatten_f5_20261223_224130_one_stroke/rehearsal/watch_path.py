"""찍는 자리로 가는 동안 그리퍼 기준점의 자리를 적는다. python3 watch_path.py 파일 초"""
import sys, time, rclpy
from dsr_msgs2.srv import GetCurrentPosx
rclpy.init(); n = rclpy.create_node('watch_path'); c = n.create_client(GetCurrentPosx, '/dsr01/dsr_controller2/aux_control/get_current_posx'); c.wait_for_service(); end = time.time() + float(sys.argv[2]); f = open(sys.argv[1], 'w')
while time.time() < end:
    r = c.call_async(GetCurrentPosx.Request()); rclpy.spin_until_future_complete(n, r, timeout_sec=2); print(round(time.time(), 2), *[round(v, 1) for v in r.result().task_pos_info[0].data[:6]], file=f, flush=True); time.sleep(.03)
rclpy.shutdown()
