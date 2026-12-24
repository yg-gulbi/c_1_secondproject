"""20:47 실제 깊이 영상을 RealSense 포인트클라우드와 같은 크기(848x480점, 점마다 20바이트)로 이 PC 안에서만 보낸다. 로봇과 카메라 없음."""
import json, os, sys, time
assert 'lo' in open(os.environ['CYCLONEDDS_URI'][7:]).read() and os.environ['ROS_DOMAIN_ID'] != '10', '이 PC 안에서만 실행'
import numpy as np, rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster
D = os.path.expanduser('~/cobot2_ws/log/live_height_20261223_204703/'); K = np.array(json.load(open(D + 'live.json'))['info']['k']).reshape(3, 3); depth = np.load(D + 'depth.npz')['depth'].astype(np.float32)
hz = float(sys.argv[1]); rclpy.init(); n = rclpy.create_node('big_cloud'); v, u = np.mgrid[:720, :1280]; pick = np.random.default_rng(0).permutation(720 * 1280)[:848 * 480]; msgs = []
for d in depth:
    z = d / 1000; p = np.stack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z], -1).reshape(-1, 3)[pick]; b = np.zeros(len(p), np.dtype([('p', '<f4', 3), ('w', '<f4'), ('rgb', '<u4')])); b['p'] = p
    m = PointCloud2(height=1, width=len(p), is_bigendian=False, point_step=20, row_step=20 * len(p), is_dense=True, fields=[PointField(name=k, offset=o, datatype=7, count=1) for k, o in (('x', 0), ('y', 4), ('z', 8), ('rgb', 16))]); m.header.frame_id = 'camera_depth_optical_frame'; m._data = __import__('array').array('B', b.tobytes()); msgs.append(m)
t = TransformStamped(); t.header.frame_id, t.child_frame_id, t.transform.rotation.w = 'camera_color_optical_frame', 'camera_depth_optical_frame', 1.0; c = StaticTransformBroadcaster(n); c.sendTransform(t)
pub = n.create_publisher(PointCloud2, '/camera/depth/color/points', 1); end = time.time() + float(sys.argv[2]); i = 0; t0 = time.time(); print('한 장', len(msgs[0].data) / 1e6, 'MB', flush=True)
while time.time() < end:
    m = msgs[i % len(msgs)]; m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); i += 1; time.sleep(max(0, t0 + i / hz - time.time()))
print(f'보낸 장수 {i}, 초당 {i / (time.time() - t0):.1f}장'); rclpy.shutdown()
