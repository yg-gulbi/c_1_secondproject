import os,time,rclpy
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CompressedImage
rclpy.init(); n=rclpy.create_node('flatten_live_color'); g=[]
s=n.create_subscription(CompressedImage,'/camera/color/image_raw/compressed',g.append,Q); t=time.time()
while not g and time.time()-t<20: rclpy.spin_once(n,timeout_sec=.2)
print('frames',len(g), g and g[0].header.stamp)
if g: open(os.environ['D']+'/color.jpg','wb').write(bytes(g[0].data))
